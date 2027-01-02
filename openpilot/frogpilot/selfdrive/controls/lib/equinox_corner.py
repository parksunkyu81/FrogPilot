"""Equinox custom: corners this car's steering cannot hold.

The EPS gives at most 3 Nm for lane keeping (openpilot already asks for all of it) and steering switches off
under 10 km/h (minSteerSpeed). 2026-12-17 and 12-21 drives: in corners tighter than 60 m the command sat at the
limit for over 0.5 s in 58% of right turns and 20% of left turns, and with the full torque and no hand on the
wheel the car held 1.1-1.8 m/s^2 to the right against about 2 to the left. The wheel then stops short of the plan.

equinox-custom also plans the speed of corners from this (Curve Speed Control). openpilot 1.0 has no such control and that is not ported: here
are the two warnings.

* EquinoxCornerWarning: says that slowing further switches the steering off, with the wheel turned (2026-12-23:
  under 15 km/h and 3 s ahead; before, only "핸들을 잡아주세요" from about 1 s ahead). No sound. The owner had the warning before
  corners tighter than the steering holds removed on 2026-12-22: it played "핸들을 잡아주세요" at the
  300 torque cap.
* EquinoxSteerLimit (2026-12-31, the owner's request): says "핸들을 잡아주세요" once the full torque does fall short of the plan,
  never ahead of a corner. FrogPilot's own steerSaturated counts from 36 km/h up only: on 12-31 at 30 km/h the command sat
  at the limit for 9 s, 1.6 m/s^2 of the 2.4 planned, without a word.

Curvature is positive to the right on this car (modelV2.orientationRate and controlsState.curvature).
"""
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

LIMIT_TORQUE = 0.98                       # of the full steering command
LIMIT_SHORT = 0.2                         # the car turns this share less than planned
LIMIT_MIN_LAT_ACCEL = 1.0                 # m/s^2 planned
LIMIT_CONFIRM_S = 0.5
LIMIT_HAND_S = 2.0                        # a driver who turned the wheel this recently has it in hand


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


class EquinoxSteerLimit:
  """The steering gives all it has and the car still turns less than planned: the driver has to take the wheel."""
  def __init__(self):
    self.short_t = 0.
    self.clear_t = CLEAR_S
    self.hand_t = LIMIT_HAND_S
    self.active = False

  @staticmethod
  def falls_short(v_ego, torque, desired_curvature, curvature):
    """torque: the steering command, -1..1, + is left. Curvature: + is right."""
    side = 1. if desired_curvature > 0. else -1.
    planned = desired_curvature * side * v_ego ** 2
    return (planned > LIMIT_MIN_LAT_ACCEL and -torque * side >= LIMIT_TORQUE and
            curvature * side * v_ego ** 2 < planned * (1. - LIMIT_SHORT))

  def update(self, dt, lat_active, steering_pressed, v_ego, torque, desired_curvature, curvature):
    """True while the alert is up. It comes once per corner."""
    self.hand_t = 0. if steering_pressed else self.hand_t + dt
    short = lat_active and self.falls_short(v_ego, torque, desired_curvature, curvature)
    self.short_t = self.short_t + dt if short else 0.
    armed = self.clear_t >= CLEAR_S
    self.clear_t = 0. if short and (self.active or not armed) else self.clear_t + dt
    if self.active:
      self.active = lat_active and not steering_pressed and self.clear_t < HOLD_S
    elif armed and self.short_t >= LIMIT_CONFIRM_S - 1e-6 and self.hand_t >= LIMIT_HAND_S:
      self.active = True
      self.clear_t = 0.
    return self.active
