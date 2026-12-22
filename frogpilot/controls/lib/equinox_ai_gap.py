"""Equinox custom: the AI step of the HUD's TR tile (docs/equinox/ai_follow_gap_v3_design.md).

T = Standard's gap + learned + signal, worked out every frame while driving.
  learned  the driver's pattern this drive: each brake press is sorted by why it came (the comma asked for more
           decel than lifting the pedal gives / too close for the driver / neither), a gas press closes up.
  signal   the comma's own decel request to the lead (longitudinalPlan.aTarget), up at once, let go over 30 s.
           Lifting the pedal gives about 0.4 m/s^2 and openpilot cannot brake this car, so it starts early, at 0.1.
Everything lives in this object only: frogpilot_process makes a new planner for every drive, so it all
starts at 0 each time. Never save it to a param.
"""
import json
import math
import os
import threading
from collections import deque

LEARN_MAX_S = 0.30
STRONG_REQUEST = 0.4       # [m/s^2] about what lifting the pedal gives
REQUEST_MEMORY_S = 2.
BRAKE_STRONG_STEP_S = 0.05
BRAKE_CLOSE_STEP_S = 0.03
GAS_STEP_S = 0.10
DECAY_PER_MIN = 0.10
COOLDOWN_S = 10.
LEAD_MIN_AGE_S = 2.
LEAD_JUMP_M = 5.
LEAD_MAX_M = 80.
CLOSING_VREL_MS = -0.3
CLOSING_MEMORY_S = 2.
LONG_MEMORY_S = 0.25       # longActive can drop on the very frame the driver presses a pedal
BRAKE_MIN_KPH = 30.
BRAKE_LEAD_MIN_KPH = 15.
GAS_MIN_KPH = 10.
GAS_GAP_MARGIN_S = 0.2
LAT_MAX = 1.5

SIGNAL_START = 0.1         # [m/s^2]
SIGNAL_GAIN = 0.5          # [s per m/s^2]
SIGNAL_MAX_S = 0.30
SIGNAL_RISE_S = 0.5
SIGNAL_RELEASE_S = 30.
SIGNAL_MIN_KPH = 30.

TR_CAP_S = 2.0
RISE_PER_S = 0.20
FALL_PER_S = 0.05
BAND_BELOW_S = 0.20
BAND_ABOVE_S = 0.15
STOP_GAP_M = 6.0           # long_mpc STOP_DISTANCE; a test keeps the two equal

LOG_INTERVAL_S = 60.
LOG_MAX_BYTES = 2 * 1024 * 1024
LOG_PATH = os.path.join(os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox"), "ai_gap.jsonl")


def clip(x, lo, hi):
  return min(max(x, lo), hi)


class AiGap:
  def __init__(self, log=True):
    self.log_enabled = log
    self.learned = 0.
    self.signal = 0.
    self.target = None
    self.brakes = {"strong": 0, "close": 0, "other": 0}
    self.gases = 0

    self._low = None
    self._requests = deque()
    self._prev_x = None
    self._lead_age = 0.
    self._last_closing_t = -1e9
    self._last_long_t = -1e9
    self._last_feedback_t = -1e9
    self._prev_gas = False
    self._prev_brake = False
    self._last_log_t = None

  def _track_lead(self, dt, v_ego, lead, x_lead, v_lead):
    if not lead:
      self._prev_x = None
      self._lead_age = 0.
      return
    new = self._prev_x is None or abs(x_lead - self._prev_x - (v_lead - v_ego) * dt) > LEAD_JUMP_M
    self._prev_x = x_lead
    self._lead_age = 0. if new else self._lead_age + dt

  def update(self, now, dt, v_ego, lead_status, x_lead, v_lead, long_active, gas, brake, lat_accel, lane_change,
             jam, floor, base, learn=True, apply_learned=True, a_target=None, for_lead=False):
    """Returns (low, mid, high), the band FollowGap keeps the TR in.

    floor, base: Standard's floor and the middle of its band [s].
    a_target: the plan's request [m/s^2], None while the plan is missing. for_lead: a lead is what limits the plan.
    """
    v_ego = max(0., float(v_ego))
    kph = v_ego * 3.6
    gas, brake = bool(gas), bool(brake)
    lead = bool(lead_status) and 0. < x_lead < LEAD_MAX_M
    self._track_lead(dt, v_ego, lead, x_lead, v_lead)

    recent_long = now - self._last_long_t <= LONG_MEMORY_S
    if long_active:
      self._last_long_t = now
    seasoned = lead and self._lead_age > LEAD_MIN_AGE_S
    v_rel = v_lead - v_ego if lead else 0.
    if lead and v_rel < CLOSING_VREL_MS:
      self._last_closing_t = now

    if a_target is not None and not math.isfinite(a_target):
      raise ValueError(f"a_target {a_target}")
    request = max(0., -float(a_target)) if a_target is not None and long_active else 0.
    if a_target is None:
      self._requests.clear()
    elif long_active:
      self._requests.append((now, request))
    while self._requests and now - self._requests[0][0] > REQUEST_MEMORY_S:
      self._requests.popleft()

    # Closing in only: a wider gap raises the request by itself and must not feed on that
    pull = 0.
    if lead and long_active and for_lead and not jam and kph > SIGNAL_MIN_KPH and v_rel < CLOSING_VREL_MS:
      pull = clip(SIGNAL_GAIN * (request - SIGNAL_START), 0., SIGNAL_MAX_S)
    self.signal += (pull - self.signal) * min(dt / (SIGNAL_RISE_S if pull > self.signal else SIGNAL_RELEASE_S), 1.)

    if learn and long_active and seasoned and kph > BRAKE_MIN_KPH:
      self.learned *= 1. - DECAY_PER_MIN * dt / 60.

    calm = abs(lat_accel) < LAT_MAX and not lane_change and not jam
    if learn and self.target is not None and recent_long and seasoned and calm and now - self._last_feedback_t >= COOLDOWN_S:
      gap = (x_lead - STOP_GAP_M) / max(v_ego, 1.)
      if brake and not self._prev_brake:
        if kph > BRAKE_MIN_KPH and v_lead * 3.6 > BRAKE_LEAD_MIN_KPH and self._requests:
          asked = max(r for _, r in self._requests)
          if asked >= STRONG_REQUEST:
            self._feedback(now, "strong", BRAKE_STRONG_STEP_S, kph, gap, asked)
          elif now - self._last_closing_t <= CLOSING_MEMORY_S and gap < self.target:
            self._feedback(now, "close", BRAKE_CLOSE_STEP_S, kph, gap, asked)
          else:   # a light, a turn: says nothing about the gap
            self.brakes["other"] += 1
            self._log(now, "other", kph, gap=round(gap, 2), request=round(asked, 2))
      elif gas and not self._prev_gas:
        if kph > GAS_MIN_KPH and v_rel > CLOSING_VREL_MS and gap > self.target - GAS_GAP_MARGIN_S:
          self._feedback(now, "gas", -GAS_STEP_S, kph, gap)
          self.gases += 1
    self._prev_gas = gas
    self._prev_brake = brake

    want = base + self.signal + (self.learned if apply_learned else 0.)
    want = clip(want, floor, TR_CAP_S)
    if self.target is None:
      self.target = want
    else:
      self.target += clip(want - self.target, -FALL_PER_S * dt, RISE_PER_S * dt)
    self.target = clip(self.target, floor, TR_CAP_S)

    if self._last_log_t is None:
      self._last_log_t = now
    elif now - self._last_log_t >= LOG_INTERVAL_S:
      self._last_log_t = now
      self._log(now, "periodic", kph)
    # FollowGap holds the TR while closing in, so the signal has to lift the band's low end too
    low = max(floor, self.target - BAND_BELOW_S * (1. - self.signal / SIGNAL_MAX_S))
    self._low = low if self._low is None else max(floor, min(low, self._low + RISE_PER_S * dt))
    return self._low, self.target, min(self.target + BAND_ABOVE_S, TR_CAP_S)

  def _feedback(self, now, kind, step, kph, gap, request=0.):
    self.learned = clip(self.learned + step, -LEARN_MAX_S, LEARN_MAX_S)
    self._last_feedback_t = now
    if kind in self.brakes:
      self.brakes[kind] += 1
    self._log(now, kind, kph, gap=round(gap, 2), request=round(request, 2))

  def _log(self, now, kind, kph, **extra):
    if not self.log_enabled:
      return
    line = json.dumps({"t": round(now, 1), "kind": kind, "kph": round(kph), "target": round(self.target, 2),
                       "learned": round(self.learned, 3), "signal": round(self.signal, 3),
                       "brakes": dict(self.brakes), "gases": self.gases, **extra}, separators=(",", ":"))

    def write():
      try:
        os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
        if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
          os.replace(LOG_PATH, LOG_PATH + ".1")
        with open(LOG_PATH, "a") as f:
          f.write(line + "\n")
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()
