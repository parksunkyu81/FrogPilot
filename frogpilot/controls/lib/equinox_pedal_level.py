#!/usr/bin/env python3
"""Equinox custom: the 0.8.14 fork's comma-pedal level tables behind FrogPilot's Acceleration Profile.

Since 2026-12-22 the owner drives with FrogPilot's own Acceleration Profile (and, if wanted, Human-Like
Acceleration and the drive-mode mapping) instead of the separate LOW / MID / HIGH / AUTO setting. On
the comma-pedal Equinox each profile keeps this car's tuned numbers (PROFILE_LEVELS): Eco = LOW,
Standard = MID, Sport = HIGH, and Sport+ one step above HIGH. FrogPilot's own Eco / Sport tables are
not used here. The AUTO learner below is no longer run (update_profile replaces update); its jam
detector still serves equinox_follow_gap.

The levels come from the owner's 0.8.14 fork (comma_pedal_profile.py, comma_pedal_auto.py,
traffic_state.py there). Their ceilings were retuned on 2026-12-23 against the owner's own
acceleration (CEILINGS); the rise rates are still the 0.8.14 ones.

A level changes two things only:
  * the planner's cruise acceleration ceiling (CEILINGS), and
  * how fast the pedal may rise (carcontroller multiplies its rise rate by RISE_SCALE).
It never touches the deceleration floor: this car cannot brake under openpilot.

AUTO starts every drive at MID and steps one level at a time by how the driver answers
openpilot's acceleration: a gas press while openpilot accelerates votes "more", a short brake
tap votes "less". Nothing is voted in a traffic jam.

Since 2026-12-18 (TASK-400) AUTO keeps two of those learners: one for the motorway, starting at
HIGH, and one for every other road, starting at MID (ZONE_*). The owner switched to HIGH by hand on
motorways; 12-16/17 logs: MID's ceiling there (0.5-0.54 m/s^2 over 80 km/h) drew the only run of
"more" votes (3 in 16 s at 80-109 km/h), while on other roads MID matched the driver's own
acceleration (its 75th percentile 1.21 / 0.90 / 0.89 m/s^2 at 0-20 / 20-40 / 40-60 km/h against
MID 1.22 / 0.85 / 0.76). "Motorway" is TmapNDA's isHighway with the car at HIGHWAY_MIN_KPH or more,
held ZONE_HOLD_S before it switches (an interchange or a flicker does not swap the level); a 60-80
km/h arterial road without that flag stays on MID.

0.8.14 ran its PID on speed error, so its accel command carried ~1.0 just to hold speed on the
highway and the learner had to subtract that hold level. FrogPilot's command is the acceleration
itself, so "accelerating" is simply the command above PUSH_ACCEL.
"""
import json
import os
import threading

from collections import deque

import numpy as np

KPH_TO_MS = 1 / 3.6

LEVELS = ("low", "mid", "high")
LEVEL_IDS = {"low": 0, "mid": 1, "high": 2, "sport_plus": 3}  # frogpilotPlan.equinoxPedalLevel
# AccelerationProfile (0 Standard, 1 Eco, 2 Sport, 3 Sport+) -> this car's table
PROFILE_LEVELS = {0: "mid", 1: "low", 2: "high", 3: "sport_plus"}
PARAM_AUTO = 3  # EquinoxPedalLevel: 0 LOW, 1 MID, 2 HIGH, 3 AUTO

# ---- ceiling and rise ----
# Cruise acceleration ceiling per level, m/s^2 (rows below: 0 / 20 / 30 / 60 / 80 / 100 / 130 km/h).
# Retuned 2026-12-23 so that from 10 to 60 km/h each level sits at the same share of the owner's own gas presses
# (sustained 0.5 s peak, ~1450 press samples from the 11-18..11-20 and 12-21/22 drives):
#   Eco ~50 %, Standard ~63 %, Sport ~75 %, Sport+ ~88 %   (the 0 km/h column is unchanged)
# The 0.8.14 MID table sagged to 55 % at 20-45 km/h, 15 % above LOW and 35 % under HIGH, so Eco and Standard
# felt alike and Standard -> Sport was a jump. Over 60 km/h there are too few presses: there the levels keep
# even steps between the 0.8.14 LOW and HIGH ends, with Standard raised (12-16/17: MID's 0.50-0.54 over
# 80 km/h drew the "more" presses).
# Before: LOW 1.15 0.98 0.73 0.61 0.50 0.38 0.32, MID 1.32 1.14 0.85 0.72 0.65 0.50 0.42,
#         HIGH 1.55 1.36 1.30 1.05 0.85 0.69 0.55, Sport+ 1.85 1.63 1.56 1.26 1.02 0.83 0.66
SPEED_BP = [kph * KPH_TO_MS for kph in (0., 20., 30., 60., 80., 100., 130.)]
CEILINGS = {
  "low": [1.15, 0.96, 0.84, 0.60, 0.50, 0.40, 0.32],
  "mid": [1.32, 1.17, 1.04, 0.77, 0.67, 0.56, 0.46],
  "high": [1.55, 1.40, 1.27, 1.00, 0.84, 0.69, 0.55],
  "sport_plus": [1.85, 1.70, 1.56, 1.26, 1.02, 0.83, 0.66],
}
# A level change while the pedal is working moves the gain at this rate instead of jumping.
GAIN_SLEW_PER_S = 0.16
RISE_SCALE = {"low": 0.90, "mid": 1.15, "high": 1.40, "sport_plus": 1.50}  # 1.50: carcontroller's cap

# ---- AUTO learner (0.8.14 comma_pedal_auto.py) ----
PUSH_ACCEL = 0.2              # m/s^2 accel command that counts as accelerating
PUSH_MIN_S = 1.0              # and for this long before a pedal press counts
PUSH_MIN_V = 3.0 * KPH_TO_MS
LAT_ACCEL_MAX = 1.5
LEAD_CLOSING_MS = -0.5
CLUSTER_S = 3.0               # presses this close together are one press
BRAKE_TAP_MAX_S = 1.5
BRAKE_TAP_KEEP_SPEED = 0.80   # a tap leaves the car at least this share of its speed
BRAKE_MIN_V = 20.0 * KPH_TO_MS

HALF_LIFE_S = 600.0           # votes halve every 10 min of engaged driving
STEP_MIN_VOTES = 2.5
STEP_SHARE = 0.65
MIN_CHANGE_INTERVAL_S = 60.0
DECIDE_INTERVAL_S = 1.0
LOG_INTERVAL_S = 300.0

LOG_PATH = os.getenv("EQUINOX_PEDAL_AUTO_LOG_PATH", "/data/log/equinox_pedal_auto.jsonl")
LOG_MAX_BYTES = 2 * 1024 * 1024

# ---- motorway / other roads (AUTO only) ----
HIGHWAY_MIN_KPH = 60.0
ZONE_HOLD_S = 10.0
ZONE_START_LEVEL = {"city": "mid", "highway": "high"}

# ---- traffic jam (0.8.14 traffic_state.py) ----
JAM_WINDOW_S = 60
JAM_MIN_SAMPLES = 20
JAM_ENTER_KPH = 25.0
JAM_LEAVE_KPH = 30.0


def level_name(param_value):
  try:
    value = int(param_value)
  except (TypeError, ValueError):
    return "mid"
  return LEVELS[value] if 0 <= value < len(LEVELS) else "mid"


def profile_level(profile):
  """AccelerationProfile value -> level name; anything unknown is Standard (MID)."""
  try:
    return PROFILE_LEVELS.get(int(profile), "mid")
  except (TypeError, ValueError):
    return "mid"


def level_ceiling(level, v_ego):
  return float(np.interp(max(v_ego, 0.), SPEED_BP, CEILINGS[level]))


def mid_ceiling(v_ego):
  return level_ceiling("mid", v_ego)


def level_gain(level, v_ego):
  """The level's ceiling as a share of Standard's; a level change slews this share."""
  return level_ceiling(level, v_ego) / mid_ceiling(v_ego)


class JamDetector:
  """Mean speed over the last minute below 25 km/h (left above 30 km/h), one sample a second."""

  def __init__(self):
    self.samples = deque(maxlen=JAM_WINDOW_S)
    self._acc_t = 0.0
    self.jam = False
    self.mean_kph = 0.0

  def update(self, v_ego, dt):
    self._acc_t += dt
    if self._acc_t >= 1.0:
      self._acc_t -= 1.0
      self.samples.append(max(0.0, float(v_ego)) * 3.6)
      if len(self.samples) >= JAM_MIN_SAMPLES:
        self.mean_kph = sum(self.samples) / len(self.samples)
        self.jam = self.mean_kph < (JAM_LEAVE_KPH if self.jam else JAM_ENTER_KPH)
    return self.jam


class PedalAutoLearner:
  """One drive of AUTO: starts at MID, steps LOW / MID / HIGH on the driver's votes."""

  def __init__(self, log=True, start="mid", zone="city"):
    self.log_enabled = log
    self.level = start
    self.zone = zone
    self.more = 0.0
    self.less = 0.0

    self._push_s = 0.0
    self._last_pedal_t = -1e9
    self._prev_gas = False
    self._prev_brake = False
    self._pending_brake = None
    self._last_decide_t = -1e9
    self._last_change_t = -1e9
    self._last_log_t = None
    self.counts = {"more": 0, "less": 0, "brake_ignored": 0, "jam_skipped": 0, "steps": 0}

  def resume(self, gas_pressed, brake_pressed):
    """Hand the pedal back to this learner after the other road type had it: no stale edges."""
    self._push_s = 0.0
    self._pending_brake = None
    self._prev_gas = bool(gas_pressed)
    self._prev_brake = bool(brake_pressed)

  def update(self, now, dt, v_ego, gas_pressed, brake_pressed, engaged, long_active,
             op_accel, lead_closing, lat_accel, lane_change, jam=False):
    """engaged: openpilot is on (votes fade); long_active: it is commanding the pedal right now."""
    gas = bool(gas_pressed)
    brake = bool(brake_pressed)
    v_ego = float(v_ego)

    if jam:
      if engaged and ((gas and not self._prev_gas) or (brake and not self._prev_brake)):
        self.counts["jam_skipped"] += 1
      self._push_s = 0.0
      self._pending_brake = None
      if gas or brake:
        self._last_pedal_t = now
      self._prev_gas = gas
      self._prev_brake = brake
      self._maybe_log(now)
      return

    if engaged:
      k = 0.5 ** (dt / HALF_LIFE_S)
      self.more *= k
      self.less *= k

    # How long openpilot has been accelerating on its own, with nothing that would make a pedal
    # press about something other than its strength.
    pushing = bool(long_active and not gas and not brake and float(op_accel) > PUSH_ACCEL and
                   v_ego > PUSH_MIN_V and not lead_closing and abs(float(lat_accel)) <= LAT_ACCEL_MAX and
                   not lane_change)
    if pushing:
      self._push_s += dt
    elif not (gas or brake):
      self._push_s = 0.0

    gas_edge = gas and not self._prev_gas
    brake_edge = brake and not self._prev_brake
    fresh = now - self._last_pedal_t >= CLUSTER_S
    if gas_edge and fresh and self._push_s >= PUSH_MIN_S:
      self._vote(now, "more", v_ego)
    elif brake_edge and fresh and self._push_s >= PUSH_MIN_S and v_ego >= BRAKE_MIN_V:
      self._pending_brake = {"t": now, "v": v_ego}
    if gas or brake:
      self._last_pedal_t = now
      if gas_edge or brake_edge:
        self._push_s = 0.0

    # A brake press that slows or stops the car says nothing about pedal strength (this car
    # cannot brake under openpilot, so the driver brakes for every light); only a tap counts.
    pending = self._pending_brake
    if pending is not None:
      held = now - pending["t"]
      if held > BRAKE_TAP_MAX_S:
        self._pending_brake = None
        self._ignored(now, pending, held, v_ego)
      elif not brake:
        self._pending_brake = None
        if v_ego >= BRAKE_TAP_KEEP_SPEED * pending["v"]:
          self._vote(now, "less", pending["v"])
        else:
          self._ignored(now, pending, held, v_ego)

    self._prev_gas = gas
    self._prev_brake = brake

    if now - self._last_decide_t >= DECIDE_INTERVAL_S:
      self._last_decide_t = now
      self._decide(now)
    self._maybe_log(now)

  def _vote(self, now, side, v):
    if side == "more":
      self.more += 1.0
    else:
      self.less += 1.0
    self.counts[side] += 1
    self._log(now, "vote_" + side, kph=round(v * 3.6))

  def _ignored(self, now, pending, held, v_now):
    self.counts["brake_ignored"] += 1
    self._log(now, "brake_ignored", kph=round(pending["v"] * 3.6), held=round(held, 2), kph_after=round(v_now * 3.6))

  def _decide(self, now):
    total = self.more + self.less
    if total <= 0.0 or now - self._last_change_t < MIN_CHANGE_INTERVAL_S:
      return
    index = LEVELS.index(self.level)
    step = 0
    if self.more >= STEP_MIN_VOTES and self.more / total >= STEP_SHARE and index < len(LEVELS) - 1:
      step = 1
    elif self.less >= STEP_MIN_VOTES and self.less / total >= STEP_SHARE and index > 0:
      step = -1
    if step:
      old = self.level
      votes = (round(self.more, 2), round(self.less, 2))
      self.level = LEVELS[index + step]
      # the votes were cast against the old level
      self.more = self.less = 0.0
      self._last_change_t = now
      self.counts["steps"] += 1
      self._log(now, "step", frm=old, to=self.level, more=votes[0], less=votes[1])

  def _maybe_log(self, now):
    if self._last_log_t is None:
      self._last_log_t = now
    if now - self._last_log_t >= LOG_INTERVAL_S:
      self._log(now, "periodic")

  def _log(self, now, reason, **extra):
    self._last_log_t = now
    if not self.log_enabled:
      return
    entry = {"reason": reason, "t": round(now, 1), "zone": self.zone, "level": self.level,
             "more": round(self.more, 2), "less": round(self.less, 2), "counts": dict(self.counts)}
    entry.update(extra)
    line = json.dumps(entry, separators=(",", ":"))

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


class EquinoxPedalLevel:
  """Per-drive level state for the FrogPilot planner (20 Hz, one instance per drive)."""

  def __init__(self, log=True):
    self.learners = {zone: PedalAutoLearner(log=log, start=start, zone=zone) for zone, start in ZONE_START_LEVEL.items()}
    self.zone = "city"
    self._zone_t = 0.0
    self.auto = self.learners[self.zone]
    self.jam_detector = JamDetector()

    self.t = 0.0
    self.is_auto = False
    self.level = "mid"
    self.gain = None
    self.changing = False
    self.max_accel = mid_ceiling(0.)
    self.rise_scale = RISE_SCALE["mid"]

  def update_zone(self, dt, v_ego, highway, gas_pressed, brake_pressed):
    """Motorway or other road (ZONE_*), switching only after ZONE_HOLD_S of the other reading."""
    want = "highway" if (highway and v_ego * 3.6 >= HIGHWAY_MIN_KPH) else "city"
    if want == self.zone:
      self._zone_t = 0.0
      return
    self._zone_t += dt
    if self._zone_t >= ZONE_HOLD_S:
      self.zone = want
      self._zone_t = 0.0
      self.auto = self.learners[want]
      self.auto.resume(gas_pressed, brake_pressed)

  def update(self, dt, param_value, v_ego, gas_pressed, brake_pressed, engaged, long_active,
             op_accel, lead_status, lead_v_rel, lat_accel, lane_change, highway=False):
    self.t += dt
    now = self.t
    try:
      self.is_auto = int(param_value) == PARAM_AUTO
    except (TypeError, ValueError):
      self.is_auto = False

    jam = self.jam_detector.update(v_ego, dt)
    self.update_zone(dt, v_ego, highway, gas_pressed, brake_pressed)
    if self.is_auto:
      self.auto.update(now, dt, v_ego, gas_pressed, brake_pressed, engaged, long_active, op_accel,
                       lead_closing=bool(lead_status) and lead_v_rel < LEAD_CLOSING_MS,
                       lat_accel=lat_accel, lane_change=lane_change, jam=jam)
      level = self.auto.level
    else:
      level = level_name(param_value)
    return self._apply(dt, level, v_ego, long_active)

  def update_profile(self, dt, profile, v_ego, long_active):
    """The ceiling for FrogPilot's Acceleration Profile on this car (PROFILE_LEVELS); no AUTO."""
    self.t += dt
    self.is_auto = False
    return self._apply(dt, profile_level(profile), v_ego, long_active)

  def _apply(self, dt, level, v_ego, long_active):
    target_gain = level_gain(level, v_ego)
    if self.gain is None or not long_active:
      self.gain = target_gain
      self.changing = False
    else:
      if level != self.level:
        self.changing = True
      if self.changing:
        self.gain += float(np.clip(target_gain - self.gain, -GAIN_SLEW_PER_S * dt, GAIN_SLEW_PER_S * dt))
        self.changing = abs(target_gain - self.gain) > 1e-6
      else:
        self.gain = target_gain

    self.level = level
    self.max_accel = mid_ceiling(v_ego) * self.gain
    self.rise_scale = RISE_SCALE[level]
    return self.max_accel
