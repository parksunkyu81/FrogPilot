"""Equinox custom: corners this car's steering cannot hold.

The EPS gives at most 3 Nm for lane keeping (openpilot already asks for all of it) and steering switches off
under 10 km/h (minSteerSpeed). 2026-12-17 and 12-21 drives: in corners tighter than 60 m the command sat at the
limit for over 0.5 s in 58% of right turns and 20% of left turns, and with the full torque and no hand on the
wheel the car held 1.1-1.8 m/s^2 to the right against about 2 to the left. The wheel then stops short of the plan.

* corner_lat_accel: the lateral accel Curve Speed Control may plan a corner with. Right corners taken under
  50 km/h get RIGHT_LAT_ACCEL; from there it blends back to the normal value at 70 km/h (no data above that).
  Openpilot cannot brake on this car, so this only lifts the pedal earlier.
* EquinoxCornerWarning: asks for hands on the wheel before a corner that needs more than the car can hold, and
  before the speed falls under the steering cutoff with the wheel turned. Replayed on those two days (3.3 h
  of steering): 57 warnings, 11 with no trouble after them; of the 59 corners where the wheel stopped short it
  warned in 31, in 18 the driver was already turning the wheel; before the cutoff in 14 of 15.

Curvature is positive to the right on this car (modelV2.orientationRate and controlsState.curvature).
"""
import numpy as np

RIGHT_LAT_ACCEL = 1.4                     # m/s^2
RIGHT_FULL_SPEED = 50. / 3.6              # corner speed up to which RIGHT_LAT_ACCEL applies
RIGHT_END_SPEED = 70. / 3.6

HORIZONS_S = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)    # how far ahead the plan is checked
WARN_RIGHT = RIGHT_LAT_ACCEL              # m/s^2 needed by the plan
WARN_LEFT = 2.2
WARN_MIN_CURVATURE = 1. / 60.             # 1/m
WARN_MAX_SPEED = 60. / 3.6
WARN_CONFIRM_S = 0.2
CLEAR_S = 2.0                             # one warning per corner: this long without the condition ends it

MIN_STEER_SPEED = 10. / 3.6               # m/s, minSteerSpeed in gm/interface.py
CUTOFF_AHEAD_S = 1.0
CUTOFF_MARGIN = 0.3                       # m/s
CUTOFF_MIN_ANGLE_DEG = 45.


def corner_lat_accel(curvature, lateral_acceleration):
  """Lateral accel limit for each road curvature (scalar or array)."""
  curvature = np.asarray(curvature, dtype=float)
  corner_speed = np.sqrt(RIGHT_LAT_ACCEL / np.maximum(curvature, 1e-6))
  right = np.interp(corner_speed, [RIGHT_FULL_SPEED, RIGHT_END_SPEED], [min(RIGHT_LAT_ACCEL, lateral_acceleration), lateral_acceleration])
  return np.where(curvature > 0., right, lateral_acceleration)


def plan_at_horizons(model):
  """Curvature and speed of modelV2's plan at HORIZONS_S."""
  if not len(model.orientationRate.z) or not len(model.velocity.x):
    return [0.] * len(HORIZONS_S), [0.] * len(HORIZONS_S)
  speeds = np.interp(HORIZONS_S, model.velocity.t, model.velocity.x)
  curvatures = np.interp(HORIZONS_S, model.orientationRate.t, model.orientationRate.z) / np.maximum(speeds, 1.)
  return curvatures.tolist(), speeds.tolist()


class EquinoxCornerWarning:
  def __init__(self):
    self.confirm_t = 0.
    self.clear_t = CLEAR_S
    self.warned = False

  @staticmethod
  def too_tight(v_ego, curvatures, speeds):
    """The plan needs more lateral accel within HORIZONS_S than the steering holds."""
    if v_ego > WARN_MAX_SPEED:
      return False
    for curvature, speed in zip(curvatures, speeds, strict=True):
      need = curvature * min(speed, v_ego) ** 2
      if abs(curvature) > WARN_MIN_CURVATURE and (need > WARN_RIGHT or need < -WARN_LEFT):
        return True
    return False

  @staticmethod
  def cutoff_ahead(v_ego, a_ego, steering_angle_deg):
    """Steering is about to switch off with the wheel still turned."""
    return (abs(steering_angle_deg) > CUTOFF_MIN_ANGLE_DEG and a_ego < 0. and v_ego > MIN_STEER_SPEED and
            v_ego + a_ego * CUTOFF_AHEAD_S < MIN_STEER_SPEED + CUTOFF_MARGIN)

  def update(self, dt, lat_active, steering_pressed, v_ego, a_ego, steering_angle_deg, curvatures, speeds):
    """True on the one frame the warning goes out."""
    condition = lat_active and (self.too_tight(v_ego, curvatures, speeds) or
                                self.cutoff_ahead(v_ego, a_ego, steering_angle_deg))
    if condition:
      self.confirm_t += dt
      self.clear_t = 0.
    else:
      self.confirm_t = 0.
      self.clear_t += dt
      if self.clear_t >= CLEAR_S:
        self.warned = False
    # a driver already turning the wheel needs no warning
    if self.confirm_t >= WARN_CONFIRM_S - 1e-6 and not self.warned and not steering_pressed:
      self.warned = True
      return True
    return False
