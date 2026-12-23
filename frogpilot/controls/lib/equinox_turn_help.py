"""Equinox custom: never push the wheel back against a driver who helps a navigation turn (P3).

0.8.14 selfdrive/controls/lib/latcontrol_torque.py DriverHelpFloor, the nav (ATC) turn branch:

  The model bends its path late, or the wrong way, for 1-3 s after the turn desire starts, so a
  driver who starts the turn by hand had the command pushing the wheel back: 2026-12-08..10 rlogs,
  34 episodes in 316 s of turn desire (9.5% of it), 17 of them at the full command, mostly with
  the plan's lateral accel still ~0 and half above 20 km/h. 12-10 boot 7365 s: 30 km/h, driver
  3.2 Nm left, command -1.00 right for 1 s. While the turn desire is on and the driver turns
  toward it, the command may not point against the turn; it can still ease off to zero, and the
  latch ends when the hand lets go (0.5 Nm for 0.1 s) or at 50 km/h.

What differs (each marked "FrogPilot:"):
  - only the turn branch: 0.8.14's low-speed tight-bend branch (DRIVER_HELP_DES_*, no turn
    desire needed) and driver_yield_limit are general steering tuning and were left out (the
    owner's choice, 2026-12-11);
  - applied in controlsd on the controller's output (actuators.torque = -output_torque), so it
    holds for FrogPilot's torque and NNFF controllers alike; 0.8.14 applied it inside
    latcontrol_torque before the sign flip, which is the same clamp;
  - 0.8.14 5018b475 (2026-12-14) is in: while the driver helps, the command keeps at least the
    plan's own feedforward toward the turn (plan_floor) instead of easing off to zero. 0.8.14's
    open-loop replay (12-11..13, 53 turn-help episodes): command toward the turn p50 0.00 -> 0.45,
    ~zero 67% -> 20% of the time. FrogPilot: the feedforward is the desired curvature's lateral
    accel less roll and latAccelOffset through the car's torque_from_lateral_accel, the same terms
    latcontrol_torque feeds forward (no error-based friction), so it fits the torque and NNFF
    controllers alike; 2026-12-16 rlogs had the command ~0 through most of the driver's turns;
  - the turn desire is frogpilotModelV2.equinoxDesire, the desire the model got (0.8.14
    lateralPlan.desire). With Turn Steering on Shadow no turn desire reaches the model, so
    nothing is clamped, as in 0.8.14 where a turn desire always reached it.

Signs as in 0.8.14 (and FrogPilot's latcontrol_torque): lateral accel is negative to the left on
this car, and driver torque pushes it toward -sign(steeringTorque).
"""
from cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL

Desire = log.Desire

TURN_HELP_MAX_SPEED = 50.0 / 3.6
DRIVER_HELP_ON_NM = 1.0          # toward the turn, same as STEER_THRESHOLD
DRIVER_HELP_OFF_NM = 0.5
DRIVER_HELP_OFF_S = 0.1

# Before the turn desire (2026-12-23, on request): the driver's blinker on a navigation turn's side with
# the point this close, and the driver pushing the wheel that way. No lane change starts there
# (equinox_desire.ATC_TURN_NO_LANE_CHANGE_M, the same distance) and the turn desire comes only at
# 15-60 m, so lane keeping pulled against the hand: 0000003c--2374 s (2026-12-23), 94-68 m before a
# right turn, driver 1.0-1.8 Nm right, command 1.00 left. The command is only let off to zero: the car
# adds nothing toward the turn, and lane keeping is back once the hand lets go.
SIGNAL_HELP_MAX_M = 100.0


def turn_dir_from_desire(desire):
  """controlsd: the nav turn side as a lateral accel direction (+1 right / -1 left), else 0."""
  if desire == Desire.turnLeft:
    return -1.0
  if desire == Desire.turnRight:
    return 1.0
  return 0.0


def signal_turn_dir(atc_type, atc_dist):
  """controlsd: the side of a navigation turn within SIGNAL_HELP_MAX_M (+1 right / -1 left), else 0.
  Only for frogpilotModelV2.equinoxTurnAutoReady: the blinker is on the turn's side and the driver has
  not cancelled that turn."""
  if not 0.0 < atc_dist <= SIGNAL_HELP_MAX_M:
    return 0.0
  if atc_type.startswith(("turn left", "atc left")):
    return -1.0
  if atc_type.startswith(("turn right", "atc right")):
    return 1.0
  return 0.0


class EquinoxTurnHelp:
  """DriverHelpFloor (turn branch). update() returns the turn's lateral accel direction (+1/-1)
  while the command must not point against it, else 0. signal_dir (signal_turn_dir) counts while no
  turn desire is out; signal_only tells controlsd to add no floor toward the turn."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = 0.0
    self.off_t = 0.0
    self.signal_only = False

  def update(self, v_ego, driver_torque, turn_dir, signal_dir=0.0):
    if turn_dir != 0.0:
      self.signal_only = False
    elif self.direction == 0.0 and signal_dir != 0.0:
      turn_dir = signal_dir
      self.signal_only = True
    if self.direction == 0.0:
      if turn_dir != 0.0 and v_ego < TURN_HELP_MAX_SPEED and -driver_torque * turn_dir >= DRIVER_HELP_ON_NM:
        self.direction = turn_dir
        self.off_t = 0.0
    else:
      help_nm = -driver_torque * self.direction
      self.off_t = self.off_t + DT_CTRL if help_nm < DRIVER_HELP_OFF_NM else 0.0
      if self.off_t >= DRIVER_HELP_OFF_S - 1e-6 or v_ego >= TURN_HELP_MAX_SPEED:
        self.reset()
    return self.direction

  @staticmethod
  def apply(steer, direction, floor=0.0):
    """Clamp controlsd's steer (= -output_torque): output_torque points toward direction by at least floor."""
    if direction > 0:
      return min(steer, -floor)
    if direction < 0:
      return max(steer, floor)
    return steer


def plan_floor(direction, desired_curvature, v_ego, roll, torque_from_lateral_accel, torque_params, steer_max=1.0):
  """0.8.14 5018b475: the plan's own feedforward torque toward direction (0..steer_max), 0 without a direction."""
  if direction == 0.0:
    return 0.0
  lat_accel = desired_curvature * v_ego ** 2 - roll * ACCELERATION_DUE_TO_GRAVITY - torque_params.latAccelOffset
  ff = float(torque_from_lateral_accel(lat_accel, torque_params))
  return min(max(ff * direction, 0.0), steer_max)


def limit_turn_opposite(curvature, turn_dir):
  """0.8.14 lateral_planner limit_turn_opposite: while a turn desire is out, the desired curvature may
  not point away from the turn; it is held at 0 (straight) instead.

  2026-12-16 rlogs: in 20% of the turn-desire time (about 11 turns) the model's curvature pointed
  away from the turn, 62% of it within 3 s of the desire starting and the rest before the wheel
  reached 90 deg, none while unwinding, and 49 of 52 samples with the driver's hands light: the
  model keeps the lane it can see until the intersection opens. 0.8.14 clipped the MPC's path and
  yaw the same way; FrogPilot's model gives the curvature itself, so it is clipped here.
  turn_dir is the lateral accel direction (+1 right / -1 left), the curvature's sign on this car."""
  if turn_dir != 0.0 and curvature * turn_dir < 0.0:
    return 0.0
  return curvature
