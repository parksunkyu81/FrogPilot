"""Equinox custom: engine braking on the closing cue (docs/equinox/engine_brake_v2_design.md).

On this car openpilot cannot brake. On 12-16 the driver pressed the brake 320 times in 94 engaged
minutes, with a median of 0.54 m/s^2. Engine braking alone gives 0.4-0.5 m/s^2 at 30-40 km/h and only
0.2-0.3 above 50 km/h (coast learner, 12-17), so a lift takes part of the slowing off the press rather
than replacing it. The pedal was often still pressed at that moment (195 of 320). This finds the cues that come
before those presses, and while one holds it asks controlsd to cap the PID output at LIFT_ACCEL.
calc_pedal_command then gives zero pedal at once, the soft fall is skipped (request under -0.5), and
the PID integrator cannot wind up against the cap.

Cues (thresholds per level; level 1 logs only):
  closing        a lead (modelProb >= 0.5) we close on by >= closing_ms, within thw_s of time gap
  lead_braking   the lead's aLeadK <= lead_decel, within lead_thw_s
  brake_predict  modelV2.meta.disengagePredictions.brakePressProbs within 4 s >= brake_prob
  plan_slowing   the longitudinal plan's accel over the next 1 s averages <= plan_decel (normal and log only)
  stop_ahead     the stop coast shadow (equinox_stop_coast.py) is in its lift phase
Auto (level 4): the Normal cues, and while the 2 min mean speed is under 20 km/h the Relaxed ones (CONGESTION_*).
Release: no cue for HOLD_S; the lead pulling away by >= OPEN_MS for OPEN_S; falling GUARD_MS or more
under the lead's speed (the car behind); gas; below MIN_SPEED_MS.
"""
import json
import math
import os
import threading
from collections import deque

import numpy as np

LOG_PATH = os.getenv("EQUINOX_ENGINE_BRAKE_LOG_PATH", os.path.join(os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox"), "engine_brake.jsonl"))
LOG_MAX_BYTES = 2 * 1024 * 1024

OFF, LOG_ONLY, RELAXED, NORMAL, AUTO = 0, 1, 2, 3, 4
LIFT_ACCEL = -0.6            # PID output cap while lifting: below calc_pedal_command's -0.5 zero-pedal line
LEAD_MIN_PROB = 0.5
MIN_SPEED_MS = 15. / 3.6
HOLD_S = 1.0                 # keep lifting this long after the last cue
OPEN_MS = 0.5                # the lead pulling away this much ...
OPEN_S = 0.5                 # ... this long ends the lift
GUARD_MS = 8. / 3.6          # never fall this far under the lead's speed (the car behind)
BRAKE_PROB_IDX = 1           # brakePressProbs t = [2, 4, 6, 8, 10] s
PLAN_LOOKAHEAD_S = 1.0

CUES = ("closing", "lead_braking", "brake_predict", "plan_slowing", "stop_ahead")
# 12-16 drives (TASK-322, TASK-328) picked these. Open-loop replay of the 12-16 drives (TASK-331, 94 engaged
# min): relaxed lifts 23.5 times / 10 min, 7.2 of them with no driver brake in 5 s (~2 km/h each), 11% of the
# time, about 1.5 s before the driver brakes. Normal with the plan cue at -0.15 lifted 32% of the time
# (the plan cue alone started 117 of 328 lifts), so normal waits for -0.3; the log-only lines refine both.
# 12-17 drives (TASK-352, 150 min): the driver pressed the gas during 31 of 216 lifts, 13 of the 35 that
# brake_predict started. Replay of the same drives through this class: brake_prob 0.6 -> 0.8 alone moves
# most of those lifts to plan_slowing (it fires in the same moments), total gas 26 -> 24; with plan_decel
# -0.3 -> -0.6 as well, gas during a lift 26 -> 13 while lifts the driver followed with a brake within 5 s
# drop 88 -> 74. Relaxed keeps its 0.1 margin over normal (0.7 -> 0.85).
LEVEL_PARAMS = {
  LOG_ONLY: dict(closing_ms=1.0, thw_s=3.0, lead_decel=-0.5, lead_thw_s=2.5, brake_prob=0.8, plan_decel=-0.6),
  RELAXED: dict(closing_ms=1.5, thw_s=2.5, lead_decel=-1.0, lead_thw_s=2.0, brake_prob=0.85, plan_decel=None),
  NORMAL: dict(closing_ms=1.0, thw_s=3.0, lead_decel=-0.5, lead_thw_s=2.5, brake_prob=0.8, plan_decel=-0.6),
}


# CONGESTION (2026-12-17, TASK-369): in stop-and-go the closing cues fire on a queue that moves again a
# moment later, and the driver presses the gas. 12-17 drives (292 lifts): with the 2 min mean speed under
# 20 km/h, 38 of 65 lifts ended in a gas press (58%), elsewhere 30 of 227 (13%). The Auto level runs the
# Normal cues and, while congested, the Relaxed ones; leaving needs the mean back over 25 km/h. Replay of the
# same drives through this class (open loop, episodes as logged): gas during a lift Normal 62, Auto 51,
# Relaxed 45; lifts followed by a driver brake within 5 s 132 / 125 / 108. Normal, Relaxed and Log Only
# themselves are unchanged.
CONGESTION_WINDOW_S = 120.
CONGESTION_ENTER_KPH = 20.
CONGESTION_LEAVE_KPH = 25.


class CongestionDetector:
  """Stop-and-go traffic: the mean speed over the last CONGESTION_WINDOW_S, with hysteresis."""

  def __init__(self):
    self.samples = None
    self.total = 0.
    self.congested = False

  def update(self, dt, v_ego):
    if self.samples is None:
      self.samples = deque(maxlen=max(1, int(round(CONGESTION_WINDOW_S / max(dt, 1e-3)))))
    kph = max(float(v_ego), 0.) * 3.6
    if len(self.samples) == self.samples.maxlen:
      self.total -= self.samples[0]
    self.samples.append(kph)
    self.total += kph
    if len(self.samples) == self.samples.maxlen:
      mean = self.total / len(self.samples)
      if not self.congested and mean < CONGESTION_ENTER_KPH:
        self.congested = True
      elif self.congested and mean > CONGESTION_LEAVE_KPH:
        self.congested = False
    return self.congested


def plan_accel_ahead(t_idxs, accels, horizon=PLAN_LOOKAHEAD_S):
  """Mean planned acceleration over the next `horizon` seconds, or None."""
  if not accels or len(t_idxs) != len(accels):
    return None
  t = np.asarray(t_idxs, float)
  a = np.asarray(accels, float)
  m = t <= horizon
  return float(a[m].mean()) if m.any() else None


def find_cues(p, v_ego, lead_status, lead_prob, lead_d, lead_v, lead_a, brake_prob4, plan_a1, stop_lift):
  cues = []
  lead = bool(lead_status) and lead_prob >= LEAD_MIN_PROB and lead_d > 0.
  thw = lead_d / max(v_ego, 0.1) if lead else math.inf
  if lead and v_ego - lead_v >= p["closing_ms"] and thw <= p["thw_s"]:
    cues.append("closing")
  if lead and lead_a <= p["lead_decel"] and thw <= p["lead_thw_s"]:
    cues.append("lead_braking")
  if brake_prob4 is not None and brake_prob4 >= p["brake_prob"]:
    cues.append("brake_predict")
  if p["plan_decel"] is not None and plan_a1 is not None and plan_a1 <= p["plan_decel"]:
    cues.append("plan_slowing")
  if stop_lift:
    cues.append("stop_ahead")
  return cues


class EquinoxEngineBrake:
  def __init__(self, log=True):
    self.log_enabled = log
    self.lift = False          # what controlsd acts on (never at OFF / LOG_ONLY)
    self.would_lift = False    # what the selected rules want, at any level
    self.cue = 0               # first cue as an index into CUES + 1, 0 none
    self.since_cue = math.inf
    self.open_t = 0.
    self.ep = None
    self.congestion = CongestionDetector()
    self.congested = False

  def update(self, now, dt, level, v_ego, long_active, gas, brake, lead_status, lead_prob, lead_d, lead_v, lead_a,
             brake_prob4, plan_a1, stop_lift):
    v_ego = max(float(v_ego), 0.)
    self.congested = self.congestion.update(dt, v_ego)
    if level <= OFF:
      self.lift = self.would_lift = False
      self.cue = 0
      self._episode_end(now, v_ego, "off")
      return False
    # Auto: the Normal cues, the Relaxed ones while congested (see CONGESTION_*)
    if level == AUTO:
      p = LEVEL_PARAMS[RELAXED] if self.congested else LEVEL_PARAMS[NORMAL]
    else:
      p = LEVEL_PARAMS.get(level, LEVEL_PARAMS[NORMAL])
    cues = find_cues(p, v_ego, lead_status, lead_prob, lead_d, lead_v, lead_a, brake_prob4, plan_a1, stop_lift) if v_ego >= MIN_SPEED_MS else []
    self.cue = CUES.index(cues[0]) + 1 if cues else 0
    self.since_cue = 0. if cues else self.since_cue + dt

    lead = bool(lead_status) and lead_prob >= LEAD_MIN_PROB
    self.open_t = self.open_t + dt if lead and lead_v - v_ego >= OPEN_MS else 0.
    release = None
    if gas:
      release = "gas"
    elif v_ego < MIN_SPEED_MS:
      release = "slow"
    elif lead and lead_v - v_ego >= GUARD_MS:
      release = "guard"
    elif self.open_t >= OPEN_S:
      release = "lead_opening"
    elif self.since_cue > HOLD_S:
      release = "no_cue"

    if self.would_lift:
      self.would_lift = release is None
    else:
      self.would_lift = bool(cues) and release is None and not brake
    self.lift = self.would_lift and level >= RELAXED and long_active

    self._episode(now, dt, level, v_ego, long_active, brake, gas, cues, release, lead, lead_d, lead_v)
    return self.lift

  # ---- one log line per lift episode ----
  def _episode(self, now, dt, level, v, long_active, brake, gas, cues, release, lead, lead_d, lead_v):
    ep = self.ep
    if ep is None:
      if not self.would_lift:
        return
      ep = self.ep = {"t0": round(now, 1), "level": level, "v0": round(v * 3.6, 1), "cue0": cues[0] if cues else "",
                      "cues": set(cues), "acted": False, "dur": 0., "brake_t": None, "brake_v": None, "v_min": v * 3.6,
                      "lead0": [round(lead_d, 1), round(lead_v * 3.6, 1)] if lead else None, "gas": False,
                      "cong": self.congested}
    ep["dur"] += dt
    ep["cues"].update(cues)
    ep["acted"] |= self.lift
    ep["v_min"] = min(ep["v_min"], v * 3.6)
    ep["gas"] |= bool(gas)
    if brake and ep["brake_t"] is None:
      ep["brake_t"] = round(ep["dur"], 1)
      ep["brake_v"] = round(v * 3.6, 1)
    if self.would_lift:
      ep["after"] = None
      return
    # lift over: watch 5 s more for a driver press it came before
    if ep.get("after") is None:
      ep["after"] = 0.
      ep["end"] = release or "brake"
      ep["v_end"] = round(v * 3.6, 1)
      ep["lead_end"] = [round(lead_d, 1), round(lead_v * 3.6, 1)] if lead else None
    ep["after"] += dt
    if ep["brake_t"] is None and brake:
      ep["brake_t"] = round(ep["dur"], 1)
    if ep["after"] >= 5. or self.would_lift:
      self._finish()

  def _episode_end(self, now, v, why):
    if self.ep is not None:
      self.ep.setdefault("end", why)
      self.ep.setdefault("v_end", round(v * 3.6, 1))
      self._finish()

  def _finish(self):
    ep, self.ep = self.ep, None
    out = {k: ep.get(k) for k in ("t0", "level", "acted", "v0", "cue0", "lead0", "end", "v_end", "lead_end", "brake_t", "brake_v", "gas", "cong")}
    out["dur"] = round(ep["dur"] - (ep.get("after") or 0.), 1)
    out["cues"] = sorted(ep["cues"])
    out["v_min"] = round(ep["v_min"], 1)
    out["no_brake"] = ep["brake_t"] is None   # a lift the driver did not follow with a brake within 5 s
    self._log(out)

  def _log(self, rec):
    if not self.log_enabled:
      return
    line = json.dumps(rec, separators=(',', ':'), ensure_ascii=False)

    def write():
      try:
        os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
        if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
          os.replace(LOG_PATH, LOG_PATH + ".1")
        with open(LOG_PATH, 'a') as f:
          f.write(line + "\n")
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()
