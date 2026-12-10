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
  - the turn desire is frogpilotModelV2.equinoxDesire, the desire the model got (0.8.14
    lateralPlan.desire). With Turn Steering on Shadow no turn desire reaches the model, so
    nothing is clamped, as in 0.8.14 where a turn desire always reached it.

Signs as in 0.8.14 (and FrogPilot's latcontrol_torque): lateral accel is negative to the left on
this car, and driver torque pushes it toward -sign(steeringTorque).
"""
from cereal import log
from openpilot.common.realtime import DT_CTRL

Desire = log.Desire

TURN_HELP_MAX_SPEED = 50.0 / 3.6
DRIVER_HELP_ON_NM = 1.0          # toward the turn, same as STEER_THRESHOLD
DRIVER_HELP_OFF_NM = 0.5
DRIVER_HELP_OFF_S = 0.1


def turn_dir_from_desire(desire):
  """controlsd: the nav turn side as a lateral accel direction (+1 right / -1 left), else 0."""
  if desire == Desire.turnLeft:
    return -1.0
  if desire == Desire.turnRight:
    return 1.0
  return 0.0


class EquinoxTurnHelp:
  """DriverHelpFloor (turn branch). update() returns the turn's lateral accel direction (+1/-1)
  while the command must not point against it, else 0."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = 0.0
    self.off_t = 0.0

  def update(self, v_ego, driver_torque, turn_dir):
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
  def apply(steer, direction):
    """Clamp controlsd's steer (= -output_torque): output_torque may not point against direction."""
    if direction > 0:
      return min(steer, 0.0)
    if direction < 0:
      return max(steer, 0.0)
    return steer
