#!/usr/bin/env python3
"""Equinox custom: the 0.8.14 launch assist (ActiveStopAccelBoost) for the comma-pedal Equinox.

Ported from the owner's 0.8.14 fork. Two parts, both off unless EquinoxLaunchBoost is on:

* LeadLaunchDetector: the lead-launch state machine of 0.8.14 dynamic_follow/__init__.py
  (_update_lead_launch_TR). A lead that stood still in front of the car and now pulls away
  (or one pulling away while the car creeps at 3-25 km/h) is a confirmed launch. While it
  lasts the following gap (TR) is blended down to 1.0 s, so the MPC does not wait for the
  full gap to open before it asks to go.
* StopAccelBoostLatch (equinox_stop_accel_boost.py, a verbatim copy): holds that launch from
  1 km/h to 25 km/h and gives the pedal a lead-scaled boost (x1.0-1.54, up to 1.21), a launch
  floor that follows the lead's own acceleration (up to 0.88), and a cap (1.10, lifted to
  1.60 for a lead that keeps going). Brake, a re-stopping lead or real closing cancels it.
  The latch runs here in the planner; card hands its outputs to the GM carcontroller, which
  turns the 0.8.14 command units into pedal with the 0.8.14 acc_mult map.

Not ported: StandstillAutoLaunch (starting the car from a stop by itself). Below 1 km/h the
pedal stays off exactly as before; the driver starts the car.

0.8.14 ran the latch at 100 Hz in controlsd and the detector at 20 Hz in the planner; here
both run at 20 Hz (DT_MDL). The latch's times are all >= 0.15 s, so only the
floor ramp (0.25 s) is coarser by one frame.
"""
import math
from collections import deque

import numpy as np

from openpilot.frogpilot.controls.lib.equinox_stop_accel_boost import (
  LAUNCH_ACCEL_CAP, STOP_ACCEL_BOOST_FACTOR, StopAccelBoostLatch, boost_floor_context_block_reasons,
)

KPH_TO_MS = 1.0 / 3.6

# ---- 0.8.14 dynamic_follow/__init__.py: lead launch ----
LEAD_LAUNCH_IDLE = 0
LEAD_LAUNCH_ARMED = 1
LEAD_LAUNCH_ACTIVE = 2
LEAD_LAUNCH_RELEASING = 3

LEAD_LAUNCH_TR = 1.0
MIN_FOLLOW_TR = 0.8   # 0.8.14 follow_gap.MIN_FOLLOW_TR = min(LOW_SPEED_FLOOR_S) (SHT)
LEAD_LAUNCH_MIN_EGO_KPH = 1.0
LEAD_LAUNCH_MAX_EGO_KPH = 25.0
LEAD_LAUNCH_ARM_MAX_EGO_KPH = 5.0
LEAD_STOP_SPEED_MS = 0.50
LEAD_RESTOP_SPEED_MS = 0.20
LEAD_START_SPEED_MS = 0.30
LEAD_START_STRONG_SPEED_MS = 0.65
LEAD_START_REL_SPEED_MS = 0.05
LEAD_START_DISTANCE_DELTA_M = 0.20
LEAD_LAUNCH_CLOSING_REL_SPEED_MS = -0.3
LEAD_LAUNCH_MIN_DISTANCE_M = 1.5
LEAD_LAUNCH_MAX_ARM_DISTANCE_M = 30.0
LEAD_LAUNCH_DISTANCE_JUMP_M = 8.0
LEAD_STOP_DISTANCE_STABILITY_M = 0.60
LEAD_STOP_CONFIRM_S = 0.5
LEAD_START_CONFIRM_S = 0.05
LEAD_LAUNCH_VISION_DROPOUT_FRAMES = 6
LEAD_LAUNCH_ARM_HOLD_S = 2.0
LEAD_LAUNCH_BRAKE_ARM_HOLD_S = 3.0
LEAD_LAUNCH_SPEED_FILTER_SAMPLES = 3
LEAD_LAUNCH_DISTANCE_FILTER_SAMPLES = 5
LEAD_LAUNCH_MAX_ACTIVE_S = 6.0
LEAD_LAUNCH_BLEND_IN_S = 0.15
LEAD_LAUNCH_BLEND_OUT_S = 1.5

LEAD_ROLL_MIN_EGO_KPH = 3.0
LEAD_ROLL_REL_SPEED_MS = 0.5
LEAD_ROLL_REARM_VREL_MS = 0.2
LEAD_ROLL_MIN_DISTANCE_M = 3.0
LEAD_ROLL_MAX_DISTANCE_M = 25.0
LEAD_ROLL_CONFIRM_S = 0.3

# Model lead acceleration is only taken from a lead the model is sure of (0.8.14 controlsd).
MODEL_LEAD_ACCEL_MIN_PROB = 0.5


class LeadLaunchDetector:
  """0.8.14 _update_lead_launch_TR, with an internal clock instead of sec_since_boot().

  0.8.14 always passed new_lead=False, so only an 8 m distance jump counts as a lead change;
  that is kept.
  """

  def __init__(self):
    self.now = 0.0
    self.state = LEAD_LAUNCH_IDLE
    self.blend = 0.0
    self.stopped_since = None
    self.start_since = None
    self.started_at = None
    self.armed_until = None
    self.armed_distance = None
    self.dropout_frames = 0
    self.speed_samples = deque(maxlen=LEAD_LAUNCH_SPEED_FILTER_SAMPLES)
    self.distance_samples = deque(maxlen=LEAD_LAUNCH_DISTANCE_FILTER_SAMPLES)
    self.filtered_speed = None
    self.last_lead_status = False
    self.last_lead_distance = None
    self.roll_rearmed = True
    self.roll_since = None
    self.roll_count = 0

  @property
  def active(self):
    return self.state == LEAD_LAUNCH_ACTIVE

  def _reset(self, immediate=True):
    self.state = LEAD_LAUNCH_IDLE if immediate else LEAD_LAUNCH_RELEASING
    self.stopped_since = None
    self.start_since = None
    self.started_at = None
    self.armed_until = None
    self.armed_distance = None
    self.dropout_frames = 0
    self.speed_samples.clear()
    self.distance_samples.clear()
    self.filtered_speed = None
    self.roll_since = None
    if immediate:
      self.blend = 0.0

  def update(self, dt, enabled, cruise_enabled, brake_pressed, v_ego, lead_status, v_lead, x_lead):
    """Returns the TR blend (0..1) toward LEAD_LAUNCH_TR."""
    self.now += dt
    now = self.now
    lead_status = bool(lead_status)
    v_ego = float(v_ego)
    v_ego_kph = v_ego * 3.6
    v_lead = float(v_lead) if lead_status else 0.0
    x_lead = float(x_lead) if lead_status else 0.0

    if not enabled:
      self._reset(immediate=True)
      self.last_lead_status = lead_status
      self.last_lead_distance = x_lead if lead_status and math.isfinite(x_lead) else None
      return 0.0

    lead_values_valid = bool(lead_status and math.isfinite(v_lead) and math.isfinite(x_lead))
    # Preserve a confirmed stationary lead while the driver holds the brake. Brake still
    # blocks the latch and all acceleration output; a brake after the launch started cancels.
    if not cruise_enabled or (brake_pressed and self.state == LEAD_LAUNCH_ACTIVE):
      self._reset(immediate=True)
    elif not lead_values_valid:
      # Vision leads can disappear for a frame or two at a stop: keep the state for a short
      # dropout, but never extend the ARMED deadline because of missing observations.
      self.dropout_frames += 1
      if self.dropout_frames > LEAD_LAUNCH_VISION_DROPOUT_FRAMES:
        self._reset(immediate=True)
        self.last_lead_status = False
        self.last_lead_distance = None
    else:
      self.dropout_frames = 0
      self.speed_samples.append(v_lead)
      self.distance_samples.append(x_lead)
      self.filtered_speed = float(np.median(self.speed_samples))

      distance_jump = bool(self.last_lead_status and self.last_lead_distance is not None and
                           abs(x_lead - self.last_lead_distance) > LEAD_LAUNCH_DISTANCE_JUMP_M)
      filtered_v_lead = self.filtered_speed
      filtered_v_rel = filtered_v_lead - v_ego
      hard_cancel = ((x_lead <= LEAD_LAUNCH_MIN_DISTANCE_M and filtered_v_rel <= 0.0) or
                     filtered_v_rel <= LEAD_LAUNCH_CLOSING_REL_SPEED_MS)

      if hard_cancel or distance_jump:
        self._reset(immediate=True)
      else:
        distance_stable = bool(len(self.distance_samples) == LEAD_LAUNCH_DISTANCE_FILTER_SAMPLES and
                               max(self.distance_samples) - min(self.distance_samples) <= LEAD_STOP_DISTANCE_STABILITY_M)
        lead_stopped = filtered_v_lead <= LEAD_STOP_SPEED_MS and distance_stable
        arm_conditions = (lead_stopped and v_ego_kph <= LEAD_LAUNCH_ARM_MAX_EGO_KPH and
                          LEAD_LAUNCH_MIN_DISTANCE_M < x_lead <= LEAD_LAUNCH_MAX_ARM_DISTANCE_M)

        # A lead stopping again cancels; it may arm afresh only after another full stop confirmation.
        lead_stopped_again = filtered_v_lead <= LEAD_RESTOP_SPEED_MS and filtered_v_rel <= 0.0
        if self.state == LEAD_LAUNCH_ACTIVE and lead_stopped_again:
          self._reset(immediate=True)

        if arm_conditions:
          if self.stopped_since is None:
            self.stopped_since = now
          elif (now - self.stopped_since >= LEAD_STOP_CONFIRM_S and
                self.state in (LEAD_LAUNCH_IDLE, LEAD_LAUNCH_RELEASING)):
            self.state = LEAD_LAUNCH_ARMED
            self.start_since = None
            self.armed_until = now + LEAD_LAUNCH_ARM_HOLD_S
            self.armed_distance = x_lead
            self.blend = 0.0
          elif self.state == LEAD_LAUNCH_ARMED:
            self.armed_until = now + LEAD_LAUNCH_ARM_HOLD_S
        else:
          self.stopped_since = None

        if self.state == LEAD_LAUNCH_ARMED:
          if brake_pressed:
            self.armed_until = now + LEAD_LAUNCH_BRAKE_ARM_HOLD_S
          distance_opening = bool(self.armed_distance is not None and
                                  x_lead - self.armed_distance >= LEAD_START_DISTANCE_DELTA_M)
          launch_detected = (filtered_v_rel >= LEAD_START_REL_SPEED_MS and
                             ((filtered_v_lead >= LEAD_START_SPEED_MS and distance_opening) or
                              filtered_v_lead >= LEAD_START_STRONG_SPEED_MS))
          if launch_detected:
            if self.start_since is None:
              self.start_since = now
            elif now - self.start_since >= LEAD_START_CONFIRM_S and not brake_pressed:
              self.state = LEAD_LAUNCH_ACTIVE
              self.started_at = now
              self.start_since = None
              self.armed_until = None
          else:
            self.start_since = None

        elif self.state == LEAD_LAUNCH_ACTIVE:
          timed_out = self.started_at is not None and now - self.started_at >= LEAD_LAUNCH_MAX_ACTIVE_S
          if v_ego_kph > LEAD_LAUNCH_MAX_EGO_KPH or timed_out:
            self._reset(immediate=False)

        # Rolling pull-away: the same launch while creeping in a queue. A new one needs the
        # lead to have stopped pulling away since the last one (re-arm).
        if filtered_v_rel < LEAD_ROLL_REARM_VREL_MS:
          self.roll_rearmed = True
        rolling = bool(self.roll_rearmed and self.state in (LEAD_LAUNCH_IDLE, LEAD_LAUNCH_RELEASING) and
                       LEAD_ROLL_MIN_EGO_KPH <= v_ego_kph <= LEAD_LAUNCH_MAX_EGO_KPH and
                       filtered_v_lead >= LEAD_START_STRONG_SPEED_MS and
                       filtered_v_rel >= LEAD_ROLL_REL_SPEED_MS and
                       LEAD_ROLL_MIN_DISTANCE_M <= x_lead <= LEAD_ROLL_MAX_DISTANCE_M)
        if rolling:
          if self.roll_since is None:
            self.roll_since = now
          elif now - self.roll_since >= LEAD_ROLL_CONFIRM_S and not brake_pressed:
            self.state = LEAD_LAUNCH_ACTIVE
            self.started_at = now
            self.armed_distance = None
            self.armed_until = None
            self.roll_rearmed = False
            self.roll_since = None
            self.roll_count += 1
        else:
          self.roll_since = None

      self.last_lead_status = True
      self.last_lead_distance = x_lead

    if self.state == LEAD_LAUNCH_ARMED and self.armed_until is not None and now > self.armed_until:
      self._reset(immediate=True)

    blend_target = float(self.state == LEAD_LAUNCH_ACTIVE and
                         LEAD_LAUNCH_MIN_EGO_KPH <= v_ego_kph <= LEAD_LAUNCH_MAX_EGO_KPH)
    if blend_target > self.blend:
      self.blend = min(blend_target, self.blend + dt / LEAD_LAUNCH_BLEND_IN_S)
    else:
      self.blend = max(blend_target, self.blend - dt / LEAD_LAUNCH_BLEND_OUT_S)

    if self.state == LEAD_LAUNCH_RELEASING and self.blend <= 0.0:
      self.state = LEAD_LAUNCH_IDLE
    return self.blend

  def lead_speed(self, v_lead):
    """The lead speed 0.8.14 published to the latch: the median-filtered one while it exists."""
    return self.filtered_speed if self.filtered_speed is not None else float(v_lead)


def launch_tr(base_tr, blend):
  base_tr = float(base_tr)
  target = min(base_tr, max(LEAD_LAUNCH_TR, MIN_FOLLOW_TR))
  return base_tr + float(blend) * (target - base_tr)


class EquinoxLaunch:
  """Detector + latch, run once per planner frame. Outputs feed frogpilotPlan."""

  def __init__(self):
    self.detector = LeadLaunchDetector()
    self.latch = StopAccelBoostLatch()   # dt set per update
    self.blend = 0.0
    self.active = False
    self.floor_accel = 0.0
    self.boost_factor = 1.0
    self.accel_cap = LAUNCH_ACCEL_CAP
    self.block_reasons = ()

  def reset_outputs(self):
    self.active = False
    self.floor_accel = 0.0
    self.boost_factor = 1.0
    self.accel_cap = LAUNCH_ACCEL_CAP

  def update(self, dt, enabled, *, cruise_enabled, long_active, v_ego, a_ego, gas_pressed, brake_pressed,
             lead_status, lead_distance, lead_v_lead, model_lead_accel, can_valid, radar_valid, radar_error,
             fcw, plan_valid, plan_source, curve_active, curve_target, speed_limit_target):
    """Returns the TR blend for launch_tr(). Sets active / floor_accel / boost_factor / accel_cap."""
    self.latch.dt = max(1e-3, float(dt))
    lead_status = bool(lead_status) and math.isfinite(float(lead_distance)) and math.isfinite(float(lead_v_lead))
    self.blend = self.detector.update(dt, enabled, cruise_enabled, brake_pressed, v_ego,
                                      lead_status, lead_v_lead, lead_distance)

    lead_speed = self.detector.lead_speed(lead_v_lead) if lead_status else 0.0
    system_ready = bool(enabled and long_active and can_valid and radar_valid and not radar_error and
                        not fcw and plan_valid)
    self.active = self.latch.update(
      system_ready,
      enabled and self.detector.active,
      v_ego,
      brake_pressed=brake_pressed,
      gas_pressed=gas_pressed,
      lead_speed=lead_speed,
      lead_relative_speed=(lead_speed - float(v_ego)) if lead_status else 0.0,
      lead_distance=float(lead_distance) if lead_status else 0.0,
      standstill_launch_enabled=False,
      lead_accel=model_lead_accel,
      model_plan_speed=float("nan"),
      lead_prob=0.0)

    self.block_reasons = tuple(boost_floor_context_block_reasons(
      can_valid=can_valid, radar_valid=radar_valid, radar_error=radar_error,
      driver_aware=True,  # driver monitoring is off on this car
      curv_driving=False, curve_active=curve_active, curve_target=curve_target,
      speed_limit_active=True, speed_limit_target=speed_limit_target, v_ego=v_ego,
      fcw=fcw, plan_valid=plan_valid, plan_age=0.0, plan_full=True, plan_source=plan_source,
    )) if self.latch.floor_allowed else ()
    context_safe = bool(self.latch.floor_allowed and not self.block_reasons)
    floor = self.latch.update_hill_response(context_safe, a_ego)

    if self.active:
      self.floor_accel = float(floor)
      self.boost_factor = float(min(STOP_ACCEL_BOOST_FACTOR, max(1.0, self.latch.boost_factor)))
      self.accel_cap = float(max(LAUNCH_ACCEL_CAP, self.latch.accel_cap))
    else:
      self.reset_outputs()
    return self.blend


def model_lead_accel(model_v2):
  """0.8.14 controlsd: radard publishes aLeadK = 0 for vision leads, so take it from the model."""
  leads = model_v2.leadsV3
  if len(leads) and leads[0].prob > MODEL_LEAD_ACCEL_MIN_PROB and len(leads[0].a):
    return float(leads[0].a[0])
  return 0.0
