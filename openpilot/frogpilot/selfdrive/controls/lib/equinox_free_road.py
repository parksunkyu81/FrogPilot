"""Equinox custom: on a free road the pedal level says how hard the car speeds up, not the driving model.

openpilot 1.0 takes the lowest of the lead, cruise and driving model (e2e) plans. On the first two drives with it (00000070, 00000071,
2027-01-02), with nobody ahead and 8+ km/h to go to the set speed, the model's was the lowest 92% of the time: 0.19 m/s^2 where equinox-custom,
which did not ask the model in normal mode, had 0.58. LOW / MID / HIGH made no difference and the driver pressed the gas.

The model's slowing down is worth keeping, and so is its hesitation. On such a road the driver braked within 8 s (15 min of drives 58-6c, which
sped up whatever the model said) 60% of the time while the model wanted less than 0.1 m/s^2, and 35% of the time above it. On 70 and 71: 20% and
4%, and above it the driver pressed the gas about five times as often as the brake.

So only when the model clearly wants to speed up (MODEL_ACCEL) its plan is raised to the cruise plan's, which has the pedal level, cameras, turns
and the ease before a likely brake in it. It is never lowered, and it is left alone near a car ahead, in a corner, at a red light and at low speed.

70 and 71 driven again with this (a model of the car): 0.19 -> 0.24-0.39 m/s^2 on the free road, by how the driving model answers a faster car.
At the 121 brakes the car was 0.1-0.3 km/h faster on average, 10 at most.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.selfdrive.controls.lib.equinox_engine_brake import FREE_GAP_S

MODEL_ACCEL = [.05, .15]           # m/s^2 the model wants: from not raised to all the way
SPEED = [20. / 3.6, 30. / 3.6]
LAT_ACCEL = [.8, 1.5]              # m/s^2, fades out in a corner
CLOSING_MS = -2.                   # a car ahead that comes nearer faster than this counts at any distance
RISE_S = 1.5                       # from nothing to all the way
FALL_S = .4


class EquinoxFreeRoad:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.share = 0.

  def reset(self):
    self.share = 0.

  def update(self, active, v_ego, lat_accel, lead_present, lead_distance, lead_v_rel, red_light, model_accel, model_stop, e2e_accel, cruise_accel):
    """Once per planner frame. active: openpilot has the pedal. model_accel: what the model wants, e2e_accel: its plan with openpilot's boost.
    Returns the plan to use for the model's."""
    near = lead_present and (lead_distance <= FREE_GAP_S * v_ego or lead_v_rel < CLOSING_MS)
    if not active or model_stop or model_accel <= 0.:
      self.share = 0.
      return e2e_accel
    want = 0.                       # let go in FALL_S: the plan for a car ahead holds at once by itself
    if not near and not red_light:
      want = float(np.interp(model_accel, MODEL_ACCEL, [0., 1.]) * np.interp(v_ego, SPEED, [0., 1.]) * np.interp(abs(lat_accel), LAT_ACCEL, [1., 0.]))
    self.share += float(np.clip(want - self.share, -self.dt / FALL_S, self.dt / RISE_S))
    if self.share >= 1.:            # the very number of the cruise plan, so that the log names it as the source
      return max(e2e_accel, cruise_accel)
    return e2e_accel + self.share * max(cruise_accel - e2e_accel, 0.)
