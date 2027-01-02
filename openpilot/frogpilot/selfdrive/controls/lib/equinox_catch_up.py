#!/usr/bin/env python3
"""Equinox custom: keep up with a lead that pulls away.

12-21/22 drives: half of the time the comma-pedal Equinox fell behind an opening lead (gap over target + 0.5 s),
neither the acceleration ceiling nor a speed limit was in the way. The plan's request took ~3 s to build up, and
the car followed it ~0.5 s late. Two parts, both only on that car:

* PedalFeedforward (longcontrol): the accel controller hands the pedal 0.25 of the planned acceleration at once
  and leaves the rest to its integrator. With the pedal gain of 0.42 that is 0.105 pedal per m/s^2, which this car
  needs at ~15 km/h; it needs 0.21 at 52 and 0.28 at 70 km/h. This adds the missing share for the speed, for a
  positive request only. Nothing is added under ~15 km/h, so launches are unchanged.
* OpeningLeadSmoothing (frogpilot_following): while the lead opens a gap that is already over target, the
  planner's accel-change and jerk costs drop to SMOOTHING_SCALE of the driving profile's. Not when the model
  expects the lead to slow down.

Closed-loop replay of 61 min of logged leads (a copy of the MPC, correlation 0.99 with the logged request, and the
measured pedal response): time behind an opening lead 13.6 -> 11.2 s/min; the car over the request by 0.3 m/s^2
1.6 -> 3.0 % of the time (2.1 -> 4.3 % in the 8 s after a driver press; resting the feedforward there did not help),
pedal direction changes 10.1 -> 11.7 /min, gap under 0.8 s 16.3 -> 16.9 %.
"""
import numpy as np

# ---- pedal feedforward ----
# m/s^2 per unit of pedal, measured with a steady pedal on the 12-21/22 drives
RESPONSE_BP = [kph / 3.6 for kph in (8.5, 16., 25., 37.5, 52.5, 70., 92.5)]
RESPONSE_V = [11.26, 9.12, 7.97, 6.42, 4.79, 3.59, 2.84]
PEDAL_GAIN = 0.42         # equinox_gm_tune's EQUINOX_PEDAL_GAIN
BASE_FEEDFORWARD = 0.25   # longcontrol's, kf of the car params until openpilot 1.0
FILTER_TAU_S = 0.2

# ---- planner smoothing ----
SMOOTHING_SCALE = 0.5
MIN_SPEED_MS = 1.5              # the launch assist has the start
OPENING_VREL = (0.3, 0.8)       # m/s, off -> full
OVER_TARGET_S = (0.0, 0.2)      # s of gap over the target, off -> full
LEAD_SLOWING_MS = -0.3          # the model's lead speed change over its next 2 s
ENTER_S = 0.3
LEAVE_S = 0.5


def extra_feedforward(v_ego):
  """Share of the planned acceleration to add to BASE_FEEDFORWARD at this speed."""
  needed = 1. / (PEDAL_GAIN * float(np.interp(v_ego, RESPONSE_BP, RESPONSE_V)))
  return max(needed - BASE_FEEDFORWARD, 0.)


class PedalFeedforward:
  def __init__(self):
    self.a_target = 0.

  def reset(self):
    self.a_target = 0.

  def update(self, a_target, v_ego, dt):
    """Accel to add to the controller's feedforward, m/s^2."""
    self.a_target += (max(float(a_target), 0.) - self.a_target) * dt / (FILTER_TAU_S + dt)
    return extra_feedforward(v_ego) * self.a_target


class OpeningLeadSmoothing:
  def __init__(self):
    self.blend = 0.

  def update(self, dt, active, v_ego, v_lead, gap_over_target_s, lead_speed_change):
    """Factor for the planner's accel-change and jerk costs: 1 as set, SMOOTHING_SCALE while catching up."""
    want = 0.
    if active and v_ego >= MIN_SPEED_MS and lead_speed_change > LEAD_SLOWING_MS:
      want = float(np.interp(v_lead - v_ego, OPENING_VREL, (0., 1.)) * np.interp(gap_over_target_s, OVER_TARGET_S, (0., 1.)))
    self.blend = float(np.clip(want, self.blend - dt / LEAVE_S, self.blend + dt / ENTER_S))
    return 1. - (1. - SMOOTHING_SCALE) * self.blend
