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
  - the turn desire is equinoxModel.equinoxDesire, the desire the model got (0.8.14
    lateralPlan.desire). With Turn Steering on Shadow no turn desire reaches the model, so
    nothing is clamped, as in 0.8.14 where a turn desire always reached it.

Signs as in 0.8.14 (and FrogPilot's latcontrol_torque): lateral accel is negative to the left on
this car, and driver torque pushes it toward -sign(steeringTorque).
"""
from collections import deque

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import MIN_SPEED, get_curvature_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants

Desire = log.Desire

TURN_HELP_MAX_SPEED = 50.0 / 3.6
DRIVER_HELP_ON_NM = 1.0          # toward the turn, same as STEER_THRESHOLD
DRIVER_HELP_OFF_NM = 0.5
DRIVER_HELP_OFF_S = 0.1
# Once the turn is completed a hand merely resting on the wheel no longer holds the help, only a real push does.
# 0000004c--1030 s (2026-12-26 fix): the road bent left right after a right turn. The turn was done at 1029.7 s and
# the driver's press (1 Nm) had ended at 1029.3 s, but the command stayed clamped at 0 until 1030.2 s with the plan at
# 0.02 1/m left and the wheel still 12-37 deg right; then it went straight to 1.00 left.
DRIVER_HELP_DONE_OFF_NM = DRIVER_HELP_ON_NM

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
  Only for equinoxModel.equinoxTurnAutoReady: the blinker is on the turn's side and the driver has
  not cancelled that turn."""
  if not 0.0 < atc_dist <= SIGNAL_HELP_MAX_M:
    return 0.0
  if atc_type.startswith(("turn left", "atc left")):
    return -1.0
  if atc_type.startswith(("turn right", "atc right")):
    return 1.0
  return 0.0


def turn_is_done(latched, end_reason):
  """controlsd: the last turn was completed. Not a pulse of the desire (still latched), a cancel or an abort."""
  return latched == 0 and end_reason == "done"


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

  def update(self, v_ego, driver_torque, turn_dir, signal_dir=0.0, turn_done=False):
    """turn_done (turn_is_done): the last turn was completed; only help that began in it ends sooner."""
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
      off_nm = DRIVER_HELP_DONE_OFF_NM if turn_done and turn_dir == 0.0 and not self.signal_only else DRIVER_HELP_OFF_NM
      self.off_t = self.off_t + DT_CTRL if help_nm < off_nm else 0.0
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


# 0.8.14 lateral_planner limit_turn_opposite: while a turn desire is out, the desired curvature may not point away
# from the turn; it is held at 0 (straight) instead.
# 2026-12-16 rlogs: in 20% of the turn-desire time (about 11 turns) the model's curvature pointed away from the turn,
# 62% of it within 3 s of the desire starting and the rest before the wheel reached 90 deg, none while unwinding, and
# 49 of 52 samples with the driver's hands light: the model keeps the lane it can see until the intersection opens.
# 0.8.14 clipped the MPC's path and yaw the same way; FrogPilot's model gives the curvature itself, so it is clipped here.
#
# That hold came on with the desire, up to 60 m out (2026-12-24, on request). On 2026-12-23 (0000003d 298 and
# 676 s, 0000003e 760 s) the driver had pushed the car toward the turn lane, so it pointed 4-7 deg to the right when
# the desire came at 55-60 m, and the hold kept it from straightening. The driver pushed it back, which cancelled the
# turn, and all of the held-back curvature came at once: 4-9 deg to the left at up to 0.6 m/s^2.
#  - before the turn can begin (equinox_desire.turn_start_m) the car may straighten, up to TURN_FAR_LAT_ACCEL;
#  - from there on it is held at straight, as before;
#  - after a cancel the limit opens at TURN_RELEASE_LAT_JERK instead of at once.
# Only this turn's own point counts, and a turn that came near stays near until it is over: on 2026-12-24 (00000040
# 867 s) the point passed 45 m before the junction and the instruction moved on to a left turn 149 m ahead. That
# distance was taken for the right turn still latched, and the car steered left for 3 s just before it.
# A turn the memory started (equinox_turn_memory.py) is far until the place where the car turned before is TURN_KNOWN_NEAR_M ahead. It
# counted as near from its start, 18-30 m before that place: on 2026-12-29 (0000005e 1314 s) the lane bent to the right before a left turn,
# the car went straight on, and the driver pushed it back into the lane, which cancelled the turn.
TURN_FAR_LAT_ACCEL = 0.4         # m/s^2
TURN_KNOWN_NEAR_M = 10.0
TURN_RELEASE_LAT_JERK = 0.4      # m/s^3
TURN_RELEASE_S = 3.0             # the limit is gone after this
TURN_PULSE_GAP_S = 0.2           # the desire drops to none for 0.1 s when it is pulsed again: keep the hold through it
TURN_LIMIT_MIN_SPEED = 3.0       # m/s, for lateral accel -> curvature


def turn_is_far(atc_type, atc_dist, start_m, turn_dir, known_m=None, alone=False):
  """The navigation point of a turn to this side is known and still further out than where the turn can begin.
  known_m: metres to where the car began this turn before, while the memory says to start it. alone: without a navigation turn."""
  if alone:
    return turn_dir != 0.0 and known_m is not None and known_m > TURN_KNOWN_NEAR_M
  side = ("turn left", "atc left") if turn_dir < 0.0 else ("turn right", "atc right")
  return turn_dir != 0.0 and atc_type.startswith(side) and atc_dist > start_m and (known_m is None or known_m > TURN_KNOWN_NEAR_M)


class EquinoxTurnOppositeLimit:
  """The hold, with room to straighten before the turn and a gradual release after a cancel. Curvature and turn_dir: + right."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.near = False
    self.release()

  def release(self):
    self.direction = 0.0
    self.lat_accel = 0.0
    self.release_t = None
    self.gap_t = 0.0

  def update(self, curvature, v_ego, turn_dir, far, cancelled, latched):
    """turn_dir: the turn desire's side (+1 right / -1 left, 0 none). cancelled: the last turn ended by the driver.
    latched: a turn is going on; the desire itself goes to none for a frame or two when it is pulsed again."""
    if turn_dir != 0.0:
      self.near |= not far
      self.direction = turn_dir
      self.lat_accel = 0.0 if self.near else TURN_FAR_LAT_ACCEL
      self.release_t = None
      self.gap_t = 0.0
    elif self.direction != 0.0 and cancelled:
      self.release_t = (self.release_t or 0.0) + DT_CTRL
      self.lat_accel += TURN_RELEASE_LAT_JERK * DT_CTRL
      if self.release_t > TURN_RELEASE_S:
        self.release()
    elif latched and self.gap_t < TURN_PULSE_GAP_S:
      self.gap_t += DT_CTRL
    else:
      self.release()
    self.near &= latched

    if self.direction == 0.0 or curvature * self.direction >= 0.0:
      return curvature
    limit = self.lat_accel / max(v_ego, TURN_LIMIT_MIN_SPEED) ** 2
    return -self.direction * min(abs(curvature), limit)


# The model's own path as the floor while the driver turns in (2026-12-26, on request). The driving model gives its
# path and its steering value (action) separately, and only the value is used. 145 navigation turns of 2026-12-19..26:
# while the driver pushed into the turn with 1 Nm or more (116 s) the value was 0.68 of the curvature the car then
# drove (median), and the path 0.94, so the floor above had little to give. 00000052--1021 s: value 0.033, path 0.09,
# car 0.098 1/m, driver 2.9 Nm.
# The path follows what the driver steers: this makes the wheel lighter, it does not start the turn.
#  - only in a turn that is latched, and only as far as the hand pushes: nothing at 0.5 Nm, all of it from 1.5 Nm on.
#    The help takes load off the hand, and less hand means less help: 1 Nm of hand is worth 0.3 of the command (0.9 Nm
#    of the EPS's 3) and the hand is read through a PATH_HELP_HAND_S filter, so the two settle. Letting go counts at once;
#  - at most PATH_HELP_MAX over the plan's floor, coming in slower than it goes out;
#  - never more than the car turns now or than the path shows 1 s ahead. While the wheel unwound under the hand
#    (28 s) the path alone was over 20% too much for 28% of the time, with this 8%.
PATH_HELP_NM = [DRIVER_HELP_OFF_NM, 1.5]
PATH_HELP_MAX = 0.3              # of the full command
PATH_HELP_RISE = 1.0             # 1/s
PATH_HELP_FALL = 3.0             # 1/s
PATH_HELP_AHEAD_S = 1.0
PATH_HELP_HAND_S = 0.3


def path_curvature(yaws, yaw_rates, speeds, v_ego, lat_delay):
  """The curvature of the model's path now (as a model without a steering value gives it) and PATH_HELP_AHEAD_S ahead."""
  t_idxs = ModelConstants.T_IDXS
  if not len(yaws) == len(yaw_rates) == len(speeds) == len(t_idxs):
    return 0.0, 0.0
  now = get_curvature_from_plan(yaws, yaw_rates, t_idxs, v_ego, lat_delay + DT_MDL)
  ahead = np.interp(PATH_HELP_AHEAD_S, t_idxs, yaw_rates) / max(np.interp(PATH_HELP_AHEAD_S, t_idxs, speeds), MIN_SPEED)
  return float(now), float(ahead)


def held_curvature(direction, path, measured):
  """The least of the path now, the path ahead and the car's own curvature, toward direction; 0 when one points away."""
  return direction * max(min(k * direction for k in (*path, measured)), 0.0)


class EquinoxPathHelp:
  """The floor toward the turn: the plan's (plan_floor), and more of it from the path while the driver pushes."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.extra = 0.0
    self.push = 0.0

  def update(self, direction, driver_torque, floor, path_floor, steer_max=1.0):
    if direction == 0.0:
      self.reset()
      return floor
    push = -driver_torque * direction
    self.push = push if push <= PATH_HELP_NM[0] else self.push + (push - self.push) * DT_CTRL / PATH_HELP_HAND_S
    share = float(np.interp(self.push, PATH_HELP_NM, [0.0, 1.0]))
    target = share * min(max(path_floor - floor, 0.0), PATH_HELP_MAX)
    self.extra += min(max(target - self.extra, -PATH_HELP_FALL * DT_CTRL), PATH_HELP_RISE * DT_CTRL)
    return min(floor + self.extra, steer_max)


# The blinker and a push toward it: as much steering as the car has, navigation or not (2026-12-27, on request).
# 880 blinkers of the logged drives, the turns over 10 km/h: while the driver pushed into the turn with 1 Nm or more the
# command was 0.21 of the full one without navigation (103 s, median) and 0.19 with it (259 s), and none at all in a
# quarter of that time. The floors above follow the plan and the path, never past the curvature the car already has.
# This one follows the hand: nothing at 0.5 Nm, everything from PUSH_HELP_NM on. The help takes load off the hand and
# less hand means less help, so the two settle; letting go counts at once, as above.
#  - a blinker and a push are also how a lane change starts. It is a turn once the turn desire is out, or from
#    PUSH_HELP_WHEEL_DEG of wheel that way (equinox_desire.DRIVER_TURN_WHEEL_DEG). Until then nothing is added, but the
#    command no longer pulls against the hand: over all of the push in those turns its median was 0.09 the other way;
#  - there is no upper wheel limit: 12 of 30 turns that got no turn desire began at a standstill, and the wheel was past
#    equinox_desire.DRIVER_TURN_MAX_WHEEL_DEG when steering came on at 10 km/h;
#  - gone while the wheel comes back or spins in faster than a driver turns it, above PUSH_HELP_SPEED, and as the
#    sideways acceleration gets to PUSH_HELP_LAT_ACCEL.
PUSH_HELP_NM = [DRIVER_HELP_OFF_NM, 1.5]
PUSH_HELP_WHEEL_DEG = 45.0
PUSH_HELP_SPEED = [30.0 / 3.6, 40.0 / 3.6]    # full help up to the first, none from the second
PUSH_HELP_LAT_ACCEL = [2.5, 3.5]              # m/s^2
PUSH_HELP_WHEEL_RATE = [-350.0, -200.0, 10.0, 40.0]   # deg/s, - is into the turn: none, all, all, none
PUSH_HELP_RATE_S = 0.1                        # filter on the wheel's speed
PUSH_HELP_BLINKER_S = 0.5                     # the lever may click back this long before the help ends
PUSH_HELP_RISE = 1.5                          # of the full command per second
PUSH_HELP_FALL = 3.0
# While it is no turn, a hand under DRIVER_HELP_ON_NM (no press) for this long ends it, too. 00000060 at 258.6 s (2026-12-29):
# after a push to the left the hand rested at under 1 Nm for 1 s and held the command at 0 all that time, with the plan
# steering back to the right. The short dips of a push that goes on (0.05-0.2 s, 0000005f at 186-188 s) do not end it.
PUSH_HELP_LIGHT_S = 0.3
# A push that begins while the turn desire is out takes over the force the car was just steering with, instead of starting at 0.
# 00000064 at 2655.05 s: the driver turned the wheel on in a right turn, so the car turned tighter than the plan (0.034 against
# 0.026 1/m) and the controller took its command from 0.65 to 0.10 in 0.3 s. The help came in from 0 and was back at 0.9 only 0.75 s later.
# It starts at the most force sent toward the turn in the last PUSH_HELP_RECENT_S, no more than PUSH_HELP_START_MAX and no more than the hand
# and the limits above allow at that moment; from there it moves at the rates above.
PUSH_HELP_RECENT_S = 0.3
PUSH_HELP_START_MAX = 0.6                     # of the full command


class EquinoxPushHelp:
  """update() returns (direction, floor): the side the driver signals and pushes to (+1 right / -1 left, 0 none) and the
  least command toward it (0..steer_max). GM driver torque, wheel angle and steering command: + is left."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.wheel_deg = None
    self.wheel_rate = 0.0
    self.sent = deque(maxlen=round(PUSH_HELP_RECENT_S / DT_CTRL))
    self.end()

  def end(self):
    self.direction = 0.0
    self.turning = False
    self.off_t = 0.0
    self.light_t = 0.0
    self.blinker_off_t = 0.0
    self.push = 0.0
    self.floor = 0.0

  def update(self, v_ego, driver_torque, wheel_deg, curvature, left_blinker, right_blinker, turn_dir, steer_max=1.0, sent_torque=0.0):
    """turn_dir (turn_dir_from_desire): the turn desire's side. sent_torque: the command last sent to the car (carOutput)."""
    self.sent.append(sent_torque)
    rate = 0.0 if self.wheel_deg is None else (wheel_deg - self.wheel_deg) / DT_CTRL
    self.wheel_deg = wheel_deg
    self.wheel_rate += (rate - self.wheel_rate) * DT_CTRL / PUSH_HELP_RATE_S
    signal = float(right_blinker) - float(left_blinker)

    takes_over = False
    if self.direction == 0.0:
      if signal == 0.0 or -driver_torque * signal < DRIVER_HELP_ON_NM or v_ego >= PUSH_HELP_SPEED[1]:
        return 0.0, 0.0
      self.direction = signal
      takes_over = turn_dir == signal
      if takes_over:
        self.push = -driver_torque * signal

    push = -driver_torque * self.direction
    self.off_t = self.off_t + DT_CTRL if push < DRIVER_HELP_OFF_NM else 0.0
    self.blinker_off_t = self.blinker_off_t + DT_CTRL if signal != self.direction else 0.0
    if (self.off_t >= DRIVER_HELP_OFF_S - 1e-6 or self.blinker_off_t >= PUSH_HELP_BLINKER_S - 1e-6 or
        signal == -self.direction or v_ego >= PUSH_HELP_SPEED[1]):
      self.end()
      return 0.0, 0.0

    self.turning |= turn_dir == self.direction or -wheel_deg * self.direction >= PUSH_HELP_WHEEL_DEG
    self.light_t = self.light_t + DT_CTRL if not self.turning and push < DRIVER_HELP_ON_NM else 0.0
    if self.light_t >= PUSH_HELP_LIGHT_S - 1e-6:
      self.end()
      return 0.0, 0.0
    if not self.turning:
      return self.direction, 0.0
    self.push = push if push <= PUSH_HELP_NM[0] else self.push + (push - self.push) * DT_CTRL / PATH_HELP_HAND_S
    share = np.interp(self.push, PUSH_HELP_NM, [0.0, 1.0])
    share *= np.interp(v_ego, PUSH_HELP_SPEED, [1.0, 0.0])
    share *= np.interp(curvature * self.direction * v_ego ** 2, PUSH_HELP_LAT_ACCEL, [1.0, 0.0])
    share *= np.interp(self.wheel_rate * self.direction, PUSH_HELP_WHEEL_RATE, [0.0, 1.0, 1.0, 0.0])
    target = float(share) * steer_max
    if takes_over:
      recent = max(-torque * self.direction for torque in self.sent)
      self.floor = min(max(recent, 0.0), PUSH_HELP_START_MAX, target)
    else:
      self.floor += min(max(target - self.floor, -PUSH_HELP_FALL * DT_CTRL), PUSH_HELP_RISE * DT_CTRL)
    return self.direction, self.floor
