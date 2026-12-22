#!/usr/bin/env python3
"""Equinox custom: the 0.8.14 following gap (TR) for the comma-pedal Equinox.

Ported from the owner's 0.8.14 fork (selfdrive/controls/lib/dynamic_follow/follow_gap.py
and the gap_scale half of follow_learner.py). On this car openpilot drives the comma pedal
only, so every deceleration beyond coasting is the driver's brake. The gap is not one fixed
time per personality but an elastic band per speed:

* Each driving profile has its own band (PROFILES), picked with the onroad TR tile: Traffic,
  Aggressive, Standard or Relaxed. Standard is the 0.8.14 MID level unchanged. Its middle
  (the gap the car settles toward, at gap_scale 1.0), in seconds:
      km/h          20    40    60    80    100   120
      Traffic      1.00  1.15  1.25  1.28  1.30  1.38   close at low speed, Standard from 60 km/h
      Aggressive   1.00  1.10  1.10  1.15  1.20  1.30   Standard's floor, a narrow band above it
      Standard     1.13  1.25  1.25  1.28  1.30  1.38
      Relaxed      1.35  1.55  1.60  1.68  1.70  1.75   room to coast (~0.35 m/s^2) instead of braking
* floor_tr(v): the closest the car may run. No profile goes under Standard's floor (0.9 s up to
  20 km/h, 1.0 s from 30 km/h, 1.3 s at 140 km/h): this car cannot brake under openpilot.
* The band runs from the floor to floor + width * gap_scale. A lead pulling away makes
  the target lean to the middle of the band (never wider), so the car follows it; a lead
  closing or slowing holds or raises the target, never lowers it. The TR moves at most
  +0.30 / -0.25 s per second, also when the profile changes.
* gap_scale (0.6-1.3) is learned: a gas press while following a lead that is not closing,
  with the gap already past the floor, shrinks it; a brake press while really running close
  to a moving lead widens it. Not learned in a jam, in corners or lane changes, within 2 s of
  a new lead, or within 10 s of the last correction. Saved to the EquinoxFollowLearn param.
  It is learned in Standard only and used by every profile: a gas press because Relaxed feels
  slow must not shrink the Standard gap.

Not ported: the 0.8.14 lead-launch TR blend (stop-and-go boost) and the lift-margin /
coast-deceleration half of the learner (that belongs to predictive coasting, TASK-009).

The MPC's distance law is TR * v + v^2/(2 b) + STOP_DISTANCE against the lead's v_lead^2/(2 b);
the "current gap" compared with the band is that law solved for TR, with FrogPilot's MPC
constants (STOP_DISTANCE 6.0 m here, 5.5 m in 0.8.14).
"""
import json
import math
import os
import threading

import numpy as np

from cereal import log

from openpilot.common.swaglog import cloudlog
from openpilot.frogpilot.controls.lib.equinox_ai_gap import AiGap
from openpilot.frogpilot.controls.lib.equinox_pedal_level import JamDetector
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import COMFORT_BRAKE, STOP_DISTANCE

# ---- band (follow_gap.py) ----
FLOOR_BP_KPH = (0.0, 20.0, 30.0, 60.0, 70.0, 80.0, 100.0, 120.0, 140.0)
FLOOR_TR_S = (0.9, 0.9, 1.0, 1.0, 1.0, 1.05, 1.1, 1.2, 1.3)   # 0.8.14 MID
RELAXED_FLOOR_TR_S = (1.10, 1.12, 1.275, 1.35, 1.39, 1.45, 1.50, 1.575, 1.65)

BAND_BP_KPH = (0.0, 20.0, 30.0, 40.0, 60.0, 100.0, 140.0)
BAND_WIDTH_S = (0.4, 0.4 + 0.1 * 20.0 / 30.0, 0.5, 0.5, 0.5, 0.4, 0.3)   # 0.8.14: 0.4 at 0, 0.5 at 30-60 km/h

STANDARD = "standard"
TRAFFIC = "traffic"
AI = "ai"
# profile: (floor per FLOOR_BP_KPH, band width per BAND_BP_KPH)
PROFILES = {
  TRAFFIC: (FLOOR_TR_S, (0.2, 0.2, 0.25, 0.3, 0.5, 0.4, 0.3)),
  "aggressive": (FLOOR_TR_S, (0.2,) * len(BAND_BP_KPH)),
  STANDARD: (FLOOR_TR_S, BAND_WIDTH_S),
  "relaxed": (RELAXED_FLOOR_TR_S, BAND_WIDTH_S),
  AI: (FLOOR_TR_S, BAND_WIDTH_S),   # only the fallback: AiGap hands FollowGap its own band
}
PERSONALITY_TO_PROFILE = {
  log.LongitudinalPersonality.aggressive: "aggressive",
  log.LongitudinalPersonality.standard: STANDARD,
  log.LongitudinalPersonality.relaxed: "relaxed",
}

AI_LOG, AI_ON, AI_LEARN = 1, 2, 3   # EquinoxAiGapMode

SCALE_MIN = 0.6
SCALE_MAX = 1.3
TR_MAX = 2.7

CLOSING_VREL_MS = -0.3
OPENING_VREL_MS = 0.3
LEAD_SLOWING_MS2 = -0.5
STABLE_DRIFT_S = 0.05
TR_RISE_PER_S = 0.30
TR_FALL_PER_S = 0.25
NEW_LEAD_JUMP_M = 5.0

PHASE_IDS = {"no_lead": 0, "stable": 1, "closing": 2, "opening": 3}

# ---- learner (follow_learner.py, gap_scale only) ----
FOLLOW_MAX_DIST_M = 80.0
LEAD_MIN_AGE_S = 2.0
CLOSING_MEMORY_S = 2.0
BRAKE_MIN_KPH = 30.0
BRAKE_LEAD_MIN_KPH = 15.0
GAS_MIN_KPH = 10.0
GAS_OP_ACCEL_MAX = 0.3
LAT_MAX = 1.5
FEEDBACK_COOLDOWN_S = 10.0
S_BRAKE_STEP = 0.02
S_GAS_STEP = 0.03
BRAKE_WIDEN_GAP_FACTOR = 1.1
GAS_AFTER_BRAKE_S = 1.5

PARAM_KEY = "EquinoxFollowLearn"
SAVE_INTERVAL_S = 60.0
LOG_INTERVAL_S = 300.0
LOG_PATH = os.getenv("EQUINOX_FOLLOW_LOG_PATH", "/data/log/equinox_follow_learn.jsonl")
LOG_MAX_BYTES = 2 * 1024 * 1024


def gap_profile(personality, traffic_mode=False, ai=False):
  if traffic_mode:
    return TRAFFIC
  if ai:
    return AI
  # selfdriveState.personality is a capnp enum, not an int: use its raw value
  try:
    return PERSONALITY_TO_PROFILE.get(int(getattr(personality, "raw", personality)), STANDARD)
  except (TypeError, ValueError):
    return STANDARD


def floor_tr(v_ego, profile=STANDARD):
  return float(np.interp(max(0.0, float(v_ego)) * 3.6, FLOOR_BP_KPH, PROFILES[profile][0]))


def band(v_ego, scale=1.0, profile=STANDARD):
  """(low, mid, high) time gaps for this speed."""
  low = floor_tr(v_ego, profile)
  width = float(np.interp(max(0.0, float(v_ego)) * 3.6, BAND_BP_KPH, PROFILES[profile][1]))
  width *= float(np.clip(scale, SCALE_MIN, SCALE_MAX))
  return low, low + 0.5 * width, low + width


def equivalent_tr(x_lead, v_lead, v_ego):
  """The TR at which the MPC would call the current gap exactly right."""
  d = x_lead + (v_lead ** 2 - v_ego ** 2) / (2.0 * COMFORT_BRAKE) - STOP_DISTANCE
  return d / max(v_ego, 1.0)


def read_gap_scale(raw):
  try:
    if isinstance(raw, bytes):
      raw = raw.decode("utf8")
    s = float(json.loads(raw).get("s", 1.0))
    return float(np.clip(s, SCALE_MIN, SCALE_MAX)) if math.isfinite(s) else 1.0
  except Exception:
    return 1.0


class FollowGap:
  def __init__(self):
    self.tr = None
    self._prev_x = None
    self.phase = "no_lead"
    self.eq_tr = 0.0
    self.profile = None
    self.easing = False   # the profile changed and tr is still on its way into the new band

  def update(self, v_ego, lead_status, x_lead, v_lead, a_lead, scale, dt, profile=STANDARD, limits=None):
    v_ego = max(0.0, float(v_ego))
    low, mid, high = limits if limits is not None else band(v_ego, scale, profile)
    if self.tr is None:
      self.tr = mid
    elif profile != self.profile:
      self.easing = True
    self.profile = profile

    if not lead_status:
      self._prev_x = None
      self.phase = "no_lead"
      target = mid
    else:
      x_lead = float(x_lead)
      v_lead = float(v_lead)
      a_lead = float(a_lead or 0.0)
      v_rel = v_lead - v_ego
      eq = equivalent_tr(x_lead, v_lead, v_ego)
      self.eq_tr = eq
      new_lead = self._prev_x is None or abs(x_lead - self._prev_x - v_rel * dt) > NEW_LEAD_JUMP_M
      self._prev_x = x_lead
      if new_lead:
        # Start from the gap the new lead actually left, inside the band.
        self.tr = float(np.clip(eq, low, high))

      if v_rel < CLOSING_VREL_MS or a_lead < LEAD_SLOWING_MS2:
        self.phase = "closing"
        target = max(self.tr, mid) if a_lead < LEAD_SLOWING_MS2 else self.tr
      elif v_rel > OPENING_VREL_MS:
        self.phase = "opening"
        target = min(self.tr, mid)
      else:
        self.phase = "stable"
        target = float(np.clip(eq + np.clip(mid - eq, -STABLE_DRIFT_S, STABLE_DRIFT_S), low, high))

    if self.easing:
      self.easing = not low <= self.tr <= high
    if self.easing:
      target = float(np.clip(target, low, high))
    step = float(np.clip(target - self.tr, -TR_FALL_PER_S * dt, TR_RISE_PER_S * dt))
    self.tr += step
    if not self.easing:
      self.tr = float(np.clip(self.tr, low, high))
    return self.tr


class GapScaleLearner:
  """gap_scale from the driver's gas and brake corrections while following a lead."""

  def __init__(self, stats=None, put_fn=None, log=True):
    self.put_fn = put_fn
    self.log_enabled = log
    self.gap_scale = read_gap_scale(stats) if stats else 1.0
    self.jam = JamDetector()

    self._lead_age = 0.0
    self._last_closing_t = -1e9
    self._prev_gas = False
    self._prev_brake = False
    self._last_brake_t = -1e9
    self._last_feedback_t = -1e9
    self.follow_m = 0.0
    self.follow_brakes = 0
    self.brakes_counted = 0
    self.gas_counted = 0
    self.jam_skipped = 0
    # per profile, every following km / brake press / gas press (jams included), to compare the profiles
    self.by_profile = {name: [0.0, 0, 0] for name in PROFILES}
    self._dirty = False
    self._last_save_t = None
    self._last_log_t = None

  def to_json(self):
    return json.dumps({"v": 1, "s": round(self.gap_scale, 3)}, separators=(",", ":"))

  def update(self, now, dt, v_ego, gas_pressed, brake_pressed, long_active, op_accel, lat_accel, lane_change,
             lead_status, lead_dist, lead_vrel, profile=STANDARD):
    v_ego = max(0.0, float(v_ego))
    gas = bool(gas_pressed)
    brake = bool(brake_pressed)
    jam = self.jam.update(v_ego, dt)

    following = bool(long_active and lead_status and 0.0 < lead_dist < FOLLOW_MAX_DIST_M)
    self._lead_age = self._lead_age + dt if (lead_status and lead_dist > 0.0) else 0.0
    learn = profile == STANDARD
    totals = self.by_profile[profile]
    if following:
      self.follow_m += v_ego * dt
      totals[0] += v_ego * dt / 1000.0
      totals[1] += int(brake and not self._prev_brake)
      totals[2] += int(gas and not self._prev_gas)
    if following and lead_vrel < CLOSING_VREL_MS:
      self._last_closing_t = now
    calm = abs(lat_accel) < LAT_MAX and not lane_change
    seasoned = self._lead_age >= LEAD_MIN_AGE_S
    floor_gap = STOP_DISTANCE + v_ego * floor_tr(v_ego, profile)

    if jam and following and ((brake and not self._prev_brake) or (gas and not self._prev_gas)):
      self.jam_skipped += 1

    if brake and not self._prev_brake and following:
      self.follow_brakes += 1
      lead_speed_kph = (v_ego + lead_vrel) * 3.6
      if (learn and not jam and seasoned and calm and v_ego * 3.6 >= BRAKE_MIN_KPH and
          lead_speed_kph >= BRAKE_LEAD_MIN_KPH and
          now - self._last_closing_t <= CLOSING_MEMORY_S and
          now - self._last_feedback_t >= FEEDBACK_COOLDOWN_S):
        self._last_feedback_t = now
        # Widen only for a brake that came from really running close.
        if lead_dist <= floor_gap * BRAKE_WIDEN_GAP_FACTOR:
          self.gap_scale = min(SCALE_MAX, self.gap_scale + S_BRAKE_STEP)
          self._dirty = True
          self._log(now, "brake_widen", kph=round(v_ego * 3.6), dist=round(lead_dist, 1))
        self.brakes_counted += 1

    if gas and not self._prev_gas and following:
      if (learn and not jam and seasoned and calm and v_ego * 3.6 >= GAS_MIN_KPH and lead_vrel > CLOSING_VREL_MS and
          lead_dist > floor_gap * 1.1 and op_accel < GAS_OP_ACCEL_MAX and
          now - self._last_brake_t > GAS_AFTER_BRAKE_S and
          now - self._last_feedback_t >= FEEDBACK_COOLDOWN_S):
        self._last_feedback_t = now
        self.gap_scale = max(SCALE_MIN, self.gap_scale - S_GAS_STEP)
        self.gas_counted += 1
        self._dirty = True
        self._log(now, "gas_shrink", kph=round(v_ego * 3.6), dist=round(lead_dist, 1))

    if brake:
      self._last_brake_t = now
    self._prev_gas = gas
    self._prev_brake = brake
    self._maybe_persist(now)

  def _maybe_persist(self, now):
    if self._last_save_t is None:
      self._last_save_t = now
      self._last_log_t = now
      return
    if self._dirty and now - self._last_save_t >= SAVE_INTERVAL_S:
      self._last_save_t = now
      self._dirty = False
      if self.put_fn is not None:
        self.put_fn(PARAM_KEY, self.to_json())
    if now - self._last_log_t >= LOG_INTERVAL_S:
      self._last_log_t = now
      self._log(now, "periodic")

  def _log(self, now, reason, **extra):
    if not self.log_enabled:
      return
    entry = {
      "t": round(now, 1), "reason": reason, "gap_scale": round(self.gap_scale, 3),
      "follow_km": round(self.follow_m / 1000.0, 2), "follow_brakes": self.follow_brakes,
      "brakes_counted": self.brakes_counted, "gas_counted": self.gas_counted, "jam_skipped": self.jam_skipped,
      "by_profile": {name: [round(km, 2), brakes, gas] for name, (km, brakes, gas) in self.by_profile.items() if km > 0.0},
    }
    entry.update(extra)
    line = json.dumps(entry, separators=(",", ":"))

    def write():
      try:
        if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
          os.replace(LOG_PATH, LOG_PATH + ".1")
        with open(LOG_PATH, "a") as f:
          f.write(line + "\n")
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()


class EquinoxFollowGap:
  """The 0.8.14 TR for FrogPilotFollowing: band + learned gap_scale, hard floor and 2.7 s cap."""

  def __init__(self, stats=None, put_fn=None, log=True):
    self.t = 0.0
    self.gap = FollowGap()
    self.learner = GapScaleLearner(stats, put_fn, log)
    self.profile = STANDARD
    self.tr = None
    self.ai = AiGap(log=log)   # this drive only, never saved

  @property
  def phase_id(self):
    return PHASE_IDS[self.gap.phase]

  @property
  def gap_scale(self):
    return self.learner.gap_scale

  def update(self, dt, v_ego, personality, lead_status, lead_dist, lead_v_lead, lead_a_lead,
             long_active, gas_pressed, brake_pressed, op_accel, lat_accel, lane_change, traffic_mode=False, ai_mode=0, ai_selected=False,
             a_target=None, for_lead=False):
    self.t += dt
    self.profile = gap_profile(personality, traffic_mode, ai_mode >= AI_ON and ai_selected)
    lead_status = bool(lead_status) and math.isfinite(float(lead_dist)) and math.isfinite(float(lead_v_lead))
    lead_vrel = float(lead_v_lead) - float(v_ego) if lead_status else 0.0

    self.learner.update(self.t, dt, v_ego, gas_pressed, brake_pressed, long_active, op_accel, lat_accel, lane_change,
                        lead_status, float(lead_dist) if lead_status else 0.0, lead_vrel, self.profile)

    limits = None
    if ai_mode >= AI_LOG and self.ai is not None:
      try:
        limits = self.ai.update(self.t, dt, v_ego, lead_status, float(lead_dist) if lead_status else 0.0,
                                float(lead_v_lead) if lead_status else 0.0, long_active, gas_pressed, brake_pressed,
                                lat_accel, lane_change, self.learner.jam.jam, *band(v_ego)[:2],
                                learn=self.profile == AI or ai_mode == AI_LOG, apply_learned=ai_mode != AI_ON,
                                a_target=a_target, for_lead=for_lead)
        if not all(math.isfinite(x) for x in limits):
          raise ValueError(f"AI gap {limits}")
      except Exception:
        cloudlog.exception("equinox_ai_gap: off for this drive")
        self.ai = limits = None

    raw = self.gap.update(v_ego, lead_status, lead_dist, lead_v_lead, lead_a_lead, self.learner.gap_scale, dt, self.profile,
                          limits if self.profile == AI else None)
    # Standard's floor is the hard one; a profile's own higher floor is kept by its band
    self.tr = max(floor_tr(v_ego), min(TR_MAX, raw))
    return self.tr
