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
* corner_steer_speed (2026-12-29): in junction turns the full torque holds less than any fixed lateral accel says. Hands off, a
  second or more at the limit and still short of the plan, curvature times speed stays about the same from 10 to 32 km/h
  (medians by speed, all drives: right 0.17-0.23, left 0.22-0.27 1/s), so a corner of this curvature needs this speed. The floor
  stays at 18 km/h (CORNER_MIN_SPEED): the steering switches off at 10 km/h, and in 83 slowdowns to a target of 13-26 km/h
  (12-26..29) the speed fell up to 6 km/h under it. A floor of 14 was tried on paper only and dropped for that (2026-12-30).
  In corners wider than about 40 m to the right and 30 m to the left the lateral accel above is the lower one, and nothing changes.
* EquinoxCornerWarning: says that slowing further switches the steering off, with the wheel turned (2026-12-23:
  under 15 km/h and 3 s ahead; before, only "핸들을 잡아주세요" from about 1 s ahead). No sound. The owner had the warning before
  corners tighter than the steering holds removed on 2026-12-22: it played "핸들을 잡아주세요" at the
  300 torque cap.
* EquinoxSteerLimit (2026-12-31, the owner's request): says "핸들을 잡아주세요" once the full torque does fall short of the plan,
  never ahead of a corner. FrogPilot's own steerSaturated counts from 36 km/h up only: on 12-31 at 30 km/h the command sat
  at the limit for 9 s, 1.6 m/s^2 of the 2.4 planned, without a word.
* EquinoxCurveExit (2026-12-31, the owner's request: less dull, with the curve speeds as they are): past the tightest part of a
  curve the plan closes in on the curve speed with twice the gap. On the 12-30/31 drives half of the time in right curves the
  car had 2.5 km/h or more to spare under its own curve speed, and the plan asked for 0.23 m/s^2 (median). The curve speed itself
  is never raised, and nothing changes while the steering is near its limit or a tighter part lies ahead. The real planner,
  1.5 m/s under the curve speed: 0.45 -> 0.65 m/s^2 after 2 s, there in 4.1 s instead of 5.1, past it by 0.4 km/h more (1.9 without
  EXIT_AHEAD_S). Closed-loop replay of 49 curves: planned accel as a curve opens 0.41 -> 0.49 m/s^2, time past what the steering
  holds 31.3 -> 32.3 s and 36.7 -> 37.0 s of about 460 (two car models). Tried and dropped: driving on until coasting is just enough for the corner ahead. It gained 0.6 km/h and put
  7-9 s more past the steering, for the model shows many corners tighter only late.

Curvature is positive to the right on this car (modelV2.orientationRate and controlsState.curvature).
"""
import numpy as np

RIGHT_LAT_ACCEL = 1.4                     # m/s^2
RIGHT_FULL_SPEED = 50. / 3.6              # corner speed up to which RIGHT_LAT_ACCEL applies
RIGHT_END_SPEED = 70. / 3.6

FAR_CURVATURE_GAIN = 1.1                  # model curvature this far ahead comes out this much tighter
FAR_CURVATURE_T = [1., 2.]                # s ahead: from no gain to the full gain

STEER_RIGHT = 0.19                        # 1/s, curvature x speed the full torque holds
STEER_LEFT = 0.25
CORNER_MIN_SPEED = 18. / 3.6              # m/s, Curve Speed Control asks for no less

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

EXIT_GAIN = 2.0                           # the gap to the curve speed, as the plan sees it
EXIT_NEAR_S = 1.0                         # the road the car is on now
EXIT_FAR_S = 5.0                          # up to here nothing may be tighter than that
EXIT_TIGHTER = 1.05
EXIT_MAX_LAT_ACCEL = 1.2                  # m/s^2, with room to what the steering holds
EXIT_MAX_STEER_SPEED = 0.17               # 1/s, curvature x speed
EXIT_BLEND_S = 0.5
EXIT_AHEAD_S = 3.0                        # what the car gains in this time at its present accel counts as reached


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


def corner_steer_speed(curvature):
  """The speed [m/s] at which the steering just holds each road curvature at its full torque (scalar or array)."""
  curvature = np.asarray(curvature, dtype=float)
  return np.where(curvature > 0., STEER_RIGHT, STEER_LEFT) / np.maximum(np.abs(curvature), 1e-6)


def corner_speed(curvature, lateral_acceleration, roll_compensation):
  """The speed [m/s] Curve Speed Control plans a corner with: the lower of comfort and steering, never under CORNER_MIN_SPEED."""
  comfort = np.sqrt(corner_geometric_lat_accel(curvature, lateral_acceleration, roll_compensation) / np.maximum(np.abs(curvature), 1e-6))
  return np.maximum(np.minimum(comfort, corner_steer_speed(curvature)), CORNER_MIN_SPEED)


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


class EquinoxCurveExit:
  """Past the tightest part of a curve: go up to the curve speed with more vigour, and ease off before it is reached."""
  def __init__(self):
    self.blend = 0.

  @staticmethod
  def opens(curvature, time_to_point, v_ego, desired_curvature):
    """curvature: the model's path (array), time_to_point: s to each of its points at this speed."""
    curvature, time_to_point = np.abs(np.asarray(curvature, dtype=float)), np.asarray(time_to_point, dtype=float)
    near = curvature[time_to_point <= EXIT_NEAR_S].max(initial=0.)
    far = curvature[(time_to_point > EXIT_NEAR_S) & (time_to_point <= EXIT_FAR_S)].max(initial=0.)
    here = max(near, abs(desired_curvature))
    return bool(far <= near * EXIT_TIGHTER and here * v_ego ** 2 < EXIT_MAX_LAT_ACCEL and here * v_ego < EXIT_MAX_STEER_SPEED)

  def update(self, dt, opens, curve_speed, v_ego, a_ego, other_limit):
    """The cruise speed for the planner. other_limit: the lowest of the other speed limits."""
    self.blend = min(self.blend + dt / EXIT_BLEND_S, 1.) if opens else max(self.blend - dt / EXIT_BLEND_S, 0.)
    if curve_speed <= v_ego:
      return curve_speed
    gap = max(curve_speed - v_ego - EXIT_AHEAD_S * max(a_ego, 0.), 0.)
    return max(min(curve_speed + self.blend * (EXIT_GAIN - 1.) * gap, other_limit), curve_speed)
