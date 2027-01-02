"""Equinox custom: what this car adds to controlsd's steering (equinox-custom had it in controlsd.py and in the NNFF controller).

  equinox_steer_cutoff   the steering goes off a little before minSteerSpeed while the car slows, so the EPS does not fault
  equinox_lane_centre    slowly to the middle of the lane
  equinox_turn_help      in a turn the wheel is never pushed back against the driver, who gets more help the more they push

The navigation (equinoxNavi) says how far a turn still is, so that the car may follow its lane until then, and on which side it will be, so that
a push that way is helped before the turn has begun. Without it a turn counts as near from its start.

The torque controller is openpilot's own (equinox-custom used FrogPilot's NNFF, which is gone). Three things of the Equinox's tuning go
into its torque_params, because lateralTorqueParameters.useParams is off on GM cars:

  LAT_ACCEL_FACTOR  2.5 is stock, this car gives about 1.6. With 2.5 the curves over 36 km/h came to 80% of the plan on the first two drives with
                    1.0 (NNFF: 92-99%). 37 of them driven again with a model of the wheel: 2.5 80%, 1.75 92%, 1.55 94% but more past the
                    plan. 1.75 is also the lowest that torqued lets itself learn (2027-01-02)
  FRICTION          0.05 is stock. equinox-custom had measured 0.105-0.119 and uses 0.08, a first step on purpose
  latAccelOffset    the learned one. Without it the integrator carries it on straight roads (+0.2 of the full command to the left) and is frozen
                    with it in junction turns, where right turns then came out weak. It fades out in a slow turn which it holds against

In junction turns the error response is not openpilot's (turn_response, 2027-01-02). Its gain is 5 to 15 times higher there than at speed, and it
holds the wheel against the plan of a third of a second ago. So as soon as the driver turns the wheel ahead of that plan, or the plan tightens, the
command goes to nothing or against the turn. When the hand comes off the wheel springs back, and the full 3 Nm does not bring it there again. NNFF
hardly did that. On the first two drives with 1.0 the command gave no help in 42% of the time in which the driver led the wheel into a turn (31%
on equinox-custom). Driving 67 turns again with a model of the wheel, the same plan and speed for both: NNFF turned 8% further."""
import time

import numpy as np

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque

from openpilot.frogpilot.selfdrive.controls.lib.equinox_atc import navi_fresh
from openpilot.frogpilot.selfdrive.controls.lib.equinox_desire import TURN_MEMORY_ALONE, turn_start_m
from openpilot.frogpilot.selfdrive.controls.lib.equinox_lane_centre import OFF, EquinoxLaneCentre
from openpilot.frogpilot.selfdrive.controls.lib.equinox_steer_cutoff import EquinoxSteerCutoff
from openpilot.frogpilot.selfdrive.controls.lib.equinox_turn_help import EquinoxPathHelp, EquinoxPushHelp, EquinoxTurnHelp, EquinoxTurnOppositeLimit, \
                                                                         held_curvature, path_curvature, plan_floor, signal_turn_dir, \
                                                                         turn_dir_from_desire, turn_is_done, turn_is_far

LaneChangeState = log.LaneChangeState

LAT_ACCEL_FACTOR = 1.75            # m/s2 that the full command gives
FRICTION = 0.08                    # torque, 1.0 is the full command
OFFSET_MAX = 0.5                   # m/s2
TURN_MIN_SPEED = 5. / 3.6
TURN_MAX_SPEED = 30. / 3.6         # m/s, the offset is back from here to TURN_FADE_SPEED
TURN_FADE_SPEED = 10.
TURN_CURVATURE = [.01, .02]        # 1/m, from no turn to a junction turn
AHEAD = [1.3, 1.8]                 # the wheel this many times past the plan: from not pushed back to openpilot's full response
HAND_S = 1.                        # so long after the driver turned the wheel it is not pushed back however far it is


def junction(v_ego, desired_curvature):
  """0 to 1: how much of a junction turn this is."""
  if v_ego < TURN_MIN_SPEED:
    return 0.
  return float(np.interp(abs(desired_curvature), TURN_CURVATURE, [0., 1.]) * np.interp(v_ego, [TURN_MAX_SPEED, TURN_FADE_SPEED], [1., 0.]))


def learned_offset(offset, valid, v_ego, desired_curvature):
  """latAccelOffset for the torque controller: a negative one is a push to the right, as is a positive curvature."""
  offset = float(np.clip(offset, -OFFSET_MAX, OFFSET_MAX)) if valid else 0.
  if offset * desired_curvature > 0.:
    offset *= 1. - junction(v_ego, desired_curvature)
  return offset


def turn_still_far(sm, turn_dir, v_ego):
  """By the navigation, or by where the car turned at this corner before (equinox_turn_memory.py)."""
  if turn_dir == 0. or not navi_fresh(sm, time.monotonic()):
    return False
  navi, side = sm["equinoxNavi"], 1 if turn_dir < 0. else 2
  alone = navi.turnMemoryStart == side + TURN_MEMORY_ALONE
  known_m = navi.turnMemoryDist if alone or navi.turnMemoryStart == side else None
  return turn_is_far(str(navi.atcType), navi.xDistToTurn, turn_start_m(v_ego, right=turn_dir > 0.), turn_dir, known_m, alone)


class EquinoxLateral:
  def __init__(self, CP, LaC):
    self.LaC = LaC
    self.steer_cutoff = EquinoxSteerCutoff(CP.minSteerSpeed)
    self.lane_centre = EquinoxLaneCentre()
    self.turn_limit = EquinoxTurnOppositeLimit()
    self.turn_help = EquinoxTurnHelp()
    self.path_help = EquinoxPathHelp()
    self.push_help = EquinoxPushHelp()
    self.hand_s = 0.                 # left of HAND_S
    self.torque = isinstance(LaC, LatControlTorque)
    if self.torque:
      LaC.update_torque_parameters(LAT_ACCEL_FACTOR, LaC.torque_params.latAccelOffset, FRICTION)

  def update_curvature(self, sm, toggles, lat_active, curvature):
    """The curvature to steer, from the model's (or the car's own while the steering is off). Right is positive."""
    if not self.torque:
      return curvature

    CS, model, turn = sm["carState"], sm["modelV2"], sm["equinoxModel"]
    # the middle of the lane first, so that the turn's limits and clip_curvature hold for the sum
    signal = CS.leftBlinker or CS.rightBlinker or model.meta.laneChangeState != LaneChangeState.off or turn.equinoxDesire != 0
    centre = self.lane_centre.update(getattr(toggles, "equinox_lane_centre", OFF), getattr(toggles, "equinox_lens_offset", 0) / 100., lat_active,
                                     CS.vEgo, CS.steeringPressed, signal, model, sm.updated["modelV2"], sm.alive["modelV2"])
    if lat_active:
      turn_dir = turn_dir_from_desire(turn.equinoxDesire)
      curvature = self.turn_limit.update(curvature + centre, CS.vEgo, turn_dir, turn_still_far(sm, turn_dir, CS.vEgo),
                                         turn.equinoxTurnEndReason == "cancel", turn.equinoxTurnLatched != 0)
    else:
      self.turn_limit.reset()
    return curvature

  def update_offset(self, sm, desired_curvature):
    if self.torque:
      learned = sm["lateralTorqueParameters"]
      valid = sm.all_checks(["lateralTorqueParameters"]) and learned.valid
      self.LaC.torque_params.latAccelOffset = learned_offset(learned.latAccelOffsetFiltered, valid, sm["carState"].vEgo, desired_curvature)

  def turn_response(self, CS, steer, curvature, desired_curvature):
    """The controller's command with another error response in a junction turn: against the plan of now, and a wheel that is ahead of it is not
    pushed back. The feedforward still follows the plan, so the wheel comes back as the plan opens."""
    toward = -CS.steeringTorque * desired_curvature > 0.
    self.hand_s = HAND_S if CS.steeringPressed and toward else max(self.hand_s - DT_CTRL, 0.)
    weight = junction(CS.vEgo, desired_curvature)
    if weight == 0.:
      return steer
    pid, params = self.LaC.pid, self.LaC.torque_params
    p = pid.k_p * (desired_curvature - curvature) * CS.vEgo ** 2
    if p * desired_curvature < 0.:
      p *= 0. if self.hand_s > 0. else float(np.interp(curvature / desired_curvature, AHEAD, [0., 1.]))
    accel = float(np.clip(pid.p + weight * (p - pid.p) + pid.i + pid.f, pid.neg_limit, pid.pos_limit))
    return -float(self.LaC.torque_from_lateral_accel(accel, params))

  def update_torque(self, sm, lat_active, steer, curvature, desired_curvature, roll, lat_delay):
    """steer: the controller's command, - is right. curvature: the car's."""
    if not self.torque:
      return steer
    if not lat_active:
      self.turn_help.reset()
      self.path_help.reset()
      self.push_help.reset()
      self.hand_s = 0.
      return steer

    CS, model, turn, LaC = sm["carState"], sm["modelV2"], sm["equinoxModel"], self.LaC
    steer = self.turn_response(CS, steer, curvature, desired_curvature)
    turn_dir = turn_dir_from_desire(turn.equinoxDesire)
    signal_dir = 0.
    if turn.equinoxTurnAutoReady and navi_fresh(sm, time.monotonic()):
      signal_dir = signal_turn_dir(str(sm["equinoxNavi"].atcType), sm["equinoxNavi"].xDistToTurn)
    help_dir = self.turn_help.update(CS.vEgo, CS.steeringTorque, turn_dir, signal_dir, turn_is_done(turn.equinoxTurnLatched, turn.equinoxTurnEndReason))

    def floor_for(k):
      return plan_floor(help_dir, k, CS.vEgo, roll, LaC.torque_from_lateral_accel, LaC.torque_params, LaC.steer_max)

    floor = path_floor = 0.
    if self.turn_help.signal_only:   # the turn has not begun: only never against the driver
      self.path_help.reset()
    else:
      if help_dir != 0. and turn.equinoxTurnLatched != 0:
        path = path_curvature(model.orientation.z, model.orientationRate.z, model.velocity.x, CS.vEgo, lat_delay)
        path_floor = floor_for(held_curvature(help_dir, path, curvature))
      floor = self.path_help.update(help_dir, CS.steeringTorque, floor_for(desired_curvature), path_floor, LaC.steer_max)
    steer = EquinoxTurnHelp.apply(steer, help_dir, floor)
    # the blinker and a push toward it: up to the full command
    return EquinoxTurnHelp.apply(steer, *self.push_help.update(CS.vEgo, CS.steeringTorque, CS.steeringAngleDeg, curvature, CS.leftBlinker, CS.rightBlinker,
                                                               turn_dir, LaC.steer_max, sm["carOutput"].actuatorsOutput.torque))

  def publish(self, sm, pm):
    """At the model's 20 Hz."""
    if sm.updated["modelV2"]:
      msg = messaging.new_message("equinoxLaneCentre")
      msg.valid = sm.valid["modelV2"]
      msg.equinoxLaneCentre.state = self.lane_centre.state
      msg.equinoxLaneCentre.offset = float(self.lane_centre.offset)
      msg.equinoxLaneCentre.learned = float(self.lane_centre.learned)
      msg.equinoxLaneCentre.accel = float(self.lane_centre.accel)
      pm.send("equinoxLaneCentre", msg)
