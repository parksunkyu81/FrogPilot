"""Equinox custom: corners this car's steering cannot hold.

The EPS gives at most 3 Nm for lane keeping (openpilot already asks for all of it) and steering switches off
under 10 km/h (minSteerSpeed). 2026-12-17 and 12-21 drives: in corners tighter than 60 m the command sat at the
limit for over 0.5 s in 58% of right turns and 20% of left turns, and with the full torque and no hand on the
wheel the car held 1.1-1.8 m/s^2 to the right against about 2 to the left. The wheel then stops short of the plan.

* corner_lat_accel: the lateral accel Curve Speed Control may plan a corner with. Right corners taken under
  50 km/h get RIGHT_LAT_ACCEL; from there it blends back to the normal value at 70 km/h (no data above that).
  Openpilot cannot brake on this car, so this only lifts the pedal earlier.
* corner_geometric_lat_accel (2026-12-23): the same limit with the road bank. The limits above were measured on
  the lateral accel the car reached, bank included, so the bank must not be added to RIGHT_LAT_ACCEL. Right
  corners from 70 km/h up and left corners stay as they were. Before, the bank estimate (median 1.2-1.6 deg even on straights) let right corners through at about
  1.8 m/s^2 on 12-23, past the 1.6 the steering held there.
* far_curvature_gain (2026-12-23): 12-21..12-23, the car's curvature came out about 1.1 times what the model had
  shown 2-9 s earlier (medians 0.95-1.3 by radius and time, both sides), so curves further ahead count 10% tighter.
* EquinoxCornerWarning: says that slowing further switches the steering off, with the wheel turned (2026-12-23:
  under 15 km/h and 3 s ahead; before, only "핸들을 잡아주세요" from about 1 s ahead). No sound. The owner had the warning before
  corners tighter than the steering holds removed on 2026-12-22: it played "핸들을 잡아주세요" at the
  300 torque cap. FrogPilot's own steerSaturated alert still covers a corner the wheel cannot hold.

Curvature is positive to the right on this car (modelV2.orientationRate and controlsState.curvature).
"""
import numpy as np

RIGHT_LAT_ACCEL = 1.4                     # m/s^2
RIGHT_FULL_SPEED = 50. / 3.6              # corner speed up to which RIGHT_LAT_ACCEL applies
RIGHT_END_SPEED = 70. / 3.6

FAR_CURVATURE_GAIN = 1.1                  # model curvature this far ahead comes out this much tighter
FAR_CURVATURE_T = [1., 2.]                # s ahead: from no gain to the full gain

WARN_CONFIRM_S = 0.1
HOLD_S = 0.3                              # stays up over a gap this short in the condition
CLEAR_S = 2.0                             # one warning per slowdown: this long without the condition ends it

MIN_STEER_SPEED = 10. / 3.6               # m/s, minSteerSpeed in gm/interface.py
CUTOFF_AHEAD_S = 3.0
CUTOFF_MAX_SPEED = 15. / 3.6
CUTOFF_MIN_DECEL = -0.2                   # m/s^2
CUTOFF_HARD_S = 1.0                       # harder braking, from any speed
CUTOFF_MARGIN = 0.3                       # m/s
CUTOFF_MIN_ANGLE_DEG = 45.


def corner_lat_accel(curvature, lateral_acceleration):
  """Lateral accel limit for each road curvature (scalar or array)."""
  curvature = np.asarray(curvature, dtype=float)
  corner_speed = np.sqrt(RIGHT_LAT_ACCEL / np.maximum(curvature, 1e-6))
  slow = np.interp(corner_speed, [RIGHT_FULL_SPEED, RIGHT_END_SPEED], [1., 0.])
  right = lateral_acceleration - slow * np.maximum(lateral_acceleration - RIGHT_LAT_ACCEL, 0.)
  return np.where(curvature > 0., right, lateral_acceleration)


def corner_geometric_lat_accel(curvature, lateral_acceleration, roll_compensation):
  """The limit with the road bank. The bank goes into the normal value only, never on top of RIGHT_LAT_ACCEL."""
  banked = np.maximum(lateral_acceleration + np.sign(curvature) * roll_compensation, 0.)
  return corner_lat_accel(curvature, banked)


def far_curvature_gain(time_to_point):
  return np.interp(time_to_point, FAR_CURVATURE_T, [1., FAR_CURVATURE_GAIN])


class EquinoxCornerWarning:
  def __init__(self):
    self.confirm_t = 0.
    self.clear_t = CLEAR_S
    self.active = False
    self.warned = False

  @staticmethod
  def cutoff_ahead(v_ego, a_ego, steering_angle_deg):
    """Steering is about to switch off with the wheel still turned."""
    if abs(steering_angle_deg) <= CUTOFF_MIN_ANGLE_DEG or v_ego <= MIN_STEER_SPEED:
      return False
    hard = a_ego < 0. and v_ego + a_ego * CUTOFF_HARD_S < MIN_STEER_SPEED + CUTOFF_MARGIN
    slow = v_ego < CUTOFF_MAX_SPEED and a_ego < CUTOFF_MIN_DECEL
    return hard or (slow and v_ego + a_ego * CUTOFF_AHEAD_S < MIN_STEER_SPEED + CUTOFF_MARGIN)

  def update(self, dt, lat_active, steering_pressed, v_ego, a_ego, steering_angle_deg):
    """True while the notice is up. It comes once per slowdown."""
    condition = lat_active and self.cutoff_ahead(v_ego, a_ego, steering_angle_deg)
    if condition:
      self.confirm_t += dt
      self.clear_t = 0.
    else:
      self.confirm_t = 0.
      self.clear_t += dt
      if self.clear_t >= CLEAR_S:
        self.warned = False
    # a driver already turning the wheel needs no notice
    if self.active:
      self.active = lat_active and not steering_pressed and self.clear_t < HOLD_S
    elif self.confirm_t >= WARN_CONFIRM_S - 1e-6 and not self.warned and not steering_pressed:
      self.active = self.warned = True
    return self.active
