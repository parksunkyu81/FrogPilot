"""Equinox custom: what the car adds to openpilot's steering, in the whole of controlsd's state_control (equinox_lateral.py)."""
import math
import time
from types import SimpleNamespace as N
from unittest import mock

import openpilot.cereal.messaging as messaging

from opendbc.car.gm.interface import CarInterface
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_lane_centre as lc
from openpilot.frogpilot.selfdrive.controls.lib import equinox_lateral as el
from openpilot.frogpilot.selfdrive.controls.lib.equinox_desire import EquinoxDesireHelper, lateral_engaged
from openpilot.frogpilot.selfdrive.controls.lib.equinox_turn_help import TURN_FAR_LAT_ACCEL
from openpilot.selfdrive.controls import controlsd

EQUINOX, OTHER = "CHEVROLET_EQUINOX_CC", "CHEVROLET_EQUINOX"
FAST, SLOW = 80. / 3.6, 20. / 3.6
LEFT, RIGHT = log.Desire.turnLeft, log.Desire.turnRight
RATE_HZ = 100


class SubMaster(dict):
  def __init__(self, services):
    super().__init__({s: getattr(messaging.new_message(s, 0) if s == "onroadEvents" else messaging.new_message(s), s) for s in services})
    self.alive, self.valid, self.updated = (dict.fromkeys(services, x) for x in (True, True, False))
    self.logMonoTime = dict.fromkeys(services, 0)
    self.recv_time = dict.fromkeys(services, 0.)

  def all_checks(self, service_list=None):
    return all(self.alive[s] and self.valid[s] for s in service_list or self)


class Loop:
  def __init__(self, model=EQUINOX, centre=lc.OFF):
    self.CP = CarInterface.get_params(model, {bus: {} for bus in range(8)}, [], False, False, False)
    with mock.patch.object(controlsd, "Params") as params, mock.patch.object(controlsd.messaging, "PubMaster"), \
         mock.patch.object(controlsd.messaging, "SubMaster", lambda services, **kwargs: SubMaster(services)):
      params.return_value.get.return_value = self.CP.to_bytes()
      self.c = controlsd.Controls()
    self.sm = self.c.sm
    self.sm.valid["lateralManeuverPlan"] = False
    self.c.equinox_toggles = N(equinox_lane_centre=centre, equinox_lens_offset=0)
    self.sm["selfdriveState"].enabled = self.sm["selfdriveState"].active = True
    self.sm["vehicleParameters"].stiffnessFactor, self.sm["vehicleParameters"].steerRatio = 1., self.CP.steerRatio
    self.n = 0

  def lanes(self, offset):
    model = self.sm["modelV2"]
    model.laneLines = [{"y": [y + offset] * 33} for y in (-5.25, -1.75, 1.75, 5.25)]
    model.laneLineProbs = [.9] * 4

  def drive(self, seconds, v=FAST, curvature=0., **state):
    CS = self.sm["carState"]
    CS.vEgo, CS.leftBlinker, CS.rightBlinker, CS.steeringTorque, CS.aEgo, CS.steeringPressed = v, False, False, 0., 0., False
    for key, value in state.items():
      setattr(CS, key, value)
    self.sm["modelV2"].action.desiredCurvature = curvature
    for _ in range(round(seconds * RATE_HZ)):
      self.n += 1
      self.sm.updated["modelV2"] = self.n % 5 == 0
      CC, _ = self.c.state_control()
    return CC

  def turn(self, desire, latched=True):
    self.sm["equinoxModel"].equinoxDesire = desire
    self.sm["equinoxModel"].equinoxTurnLatched = (1 if desire == LEFT else 2) if latched else 0


def test_only_the_equinox_has_it():
  loop = Loop(OTHER, lc.ON)
  assert loop.c.equinox_lateral is None
  loop.lanes(.14)
  assert loop.drive(30.).actuators.curvature == 0.


@pytest.mark.parametrize("model, active", [(EQUINOX, False), (OTHER, True)])
def test_the_steering_goes_off_a_little_early_while_slowing(model, active):
  loop = Loop(model)
  loop.c.CP = loop.CP.as_builder() if hasattr(loop.CP, "as_builder") else loop.CP
  loop.c.CP.minSteerSpeed = 10. / 3.6
  if loop.c.equinox_lateral is not None:
    loop.c.equinox_lateral.steer_cutoff = el.EquinoxSteerCutoff(10. / 3.6)
  assert loop.drive(.1, 20. / 3.6, aEgo=-1.6).latActive
  assert loop.drive(.01, 10.4 / 3.6, aEgo=-1.6).latActive == active
  assert not loop.drive(.01, 9.9 / 3.6, aEgo=-1.6).latActive


def test_slowly_to_the_middle_of_the_lane():
  loop = Loop(centre=lc.HALF)
  loop.lanes(.14)
  assert loop.drive(60.).actuators.curvature * FAST ** 2 == pytest.approx(lc.LIMIT[lc.HALF], rel=1e-3)
  assert loop.drive(2., rightBlinker=True).actuators.curvature == pytest.approx(0., abs=1e-6)
  loop.drive(10.)
  loop.turn(LEFT)
  assert loop.drive(2.).actuators.curvature == pytest.approx(0., abs=1e-6)


def test_no_middle_of_the_lane_without_the_setting():
  for toggles in (None, N(), N(equinox_lane_centre=lc.OFF)):
    loop = Loop()
    loop.c.equinox_toggles = toggles
    loop.lanes(.14)
    assert loop.drive(30.).actuators.curvature == 0.


def test_the_state_is_sent_with_the_model():
  loop = Loop(centre=lc.HALF)
  loop.lanes(.14)
  CC = loop.drive(20.)
  loop.sm.updated["modelV2"] = True
  loop.c.pm.send.reset_mock()
  loop.c.equinox_lateral.publish(loop.sm, loop.c.pm)
  (service, msg), = [call.args for call in loop.c.pm.send.call_args_list]
  assert service == "equinoxLaneCentre" and msg.equinoxLaneCentre.state == lc.STATE_MEASURING and msg.equinoxLaneCentre.accel > 0.
  assert CC.actuators.curvature > 0.


@pytest.mark.parametrize("side, desire", [(-1., LEFT), (1., RIGHT)])
def test_a_turn_is_never_steered_the_other_way(side, desire):
  assert Loop().drive(2., SLOW, curvature=-side * .01).actuators.curvature * side < 0.
  loop = Loop()
  loop.turn(desire)
  assert loop.drive(2., SLOW, curvature=-side * .01).actuators.curvature == pytest.approx(0., abs=1e-6)


@pytest.mark.parametrize("side, desire", [(-1., LEFT), (1., RIGHT)])
def test_in_a_turn_the_wheel_does_not_push_back(side, desire):
  # the wheel is past the plan: openpilot pulls it back, against a driver who turns it
  against = {"v": SLOW, "curvature": side * .01, "steeringAngleDeg": -side * 120., "steeringTorque": -side * 1.5, "steeringPressed": True}
  free = Loop().drive(2., **against).actuators.torque
  loop = Loop()
  loop.turn(desire)
  held = loop.drive(2., **against).actuators.torque
  assert free * -side < -.1              # torque: + left
  assert held * -side >= 0.


@pytest.mark.parametrize("side", [-1., 1.])
def test_a_push_with_the_blinker_gets_help(side):
  push = {"v": SLOW, "curvature": 0., "steeringAngleDeg": -side * 60., "steeringPressed": True, "leftBlinker": side < 0., "rightBlinker": side > 0.}
  loop = Loop()
  out = 0.
  for _ in range(200):
    out = loop.drive(.01, steeringTorque=-side * 2.5, **push).actuators.torque
    loop.sm["carOutput"].actuatorsOutput.torque = out
  assert out * -side > .3


def test_nothing_is_left_over_after_the_steering_was_off():
  loop = Loop()
  loop.turn(RIGHT)
  loop.drive(1., SLOW, curvature=.02, steeringTorque=-2.)
  assert loop.c.equinox_lateral.turn_help.direction != 0.
  loop.sm["selfdriveState"].active = False
  assert loop.drive(.1, SLOW).actuators.torque == 0.
  assert loop.c.equinox_lateral.turn_help.direction == 0. and loop.c.equinox_lateral.turn_limit.direction == 0.


def test_the_learned_offset_reaches_the_controller():
  loop = Loop()
  params = loop.sm["lateralTorqueParameters"]
  params.latAccelOffsetFiltered = -.35
  assert loop.drive(.01).actuators.torque == pytest.approx(0., abs=1e-6)       # not valid yet
  params.valid = True
  assert loop.drive(.01).actuators.torque == pytest.approx(-.35 / loop.c.LaC.torque_params.latAccelFactor, abs=.01)   # to the right
  loop.sm.alive["lateralTorqueParameters"] = False
  assert loop.drive(.01).actuators.torque == pytest.approx(0., abs=.01)
  assert loop.c.LaC.torque_params.friction == pytest.approx(el.FRICTION)
  assert Loop(OTHER).c.LaC.torque_params.friction != pytest.approx(el.FRICTION)


@pytest.mark.parametrize("side", [-1., 1.])
def test_a_curve_gets_the_torque_this_car_needs(side):
  """The wheel is where the plan wants it: the command is the curve's acceleration over what the full command gives."""
  accel = 1.
  def torque(model):
    loop = Loop(model)
    angle = abs(math.degrees(loop.c.VM.get_steer_from_curvature(accel / FAST ** 2, FAST, 0.)))
    return loop.drive(3., curvature=side * accel / FAST ** 2, steeringAngleDeg=-side * angle).actuators.torque * -side
  assert torque(EQUINOX) == pytest.approx(accel / el.LAT_ACCEL_FACTOR, abs=.1)
  assert torque(EQUINOX) > torque(OTHER) * 1.25


def test_the_limits_follow_the_factor():
  loop = Loop()
  LaC = loop.c.LaC
  assert LaC.pid.pos_limit == pytest.approx(el.LAT_ACCEL_FACTOR * LaC.steer_max)
  assert LaC.pid.neg_limit == pytest.approx(-el.LAT_ACCEL_FACTOR * LaC.steer_max)
  assert abs(loop.drive(3., curvature=.02).actuators.torque) == pytest.approx(LaC.steer_max)
  assert loop.CP.lateralTuning.torque.latAccelFactor == pytest.approx(2.5)      # torqued goes on from the stock one


def test_the_offset_gives_way_only_in_a_slow_turn_it_holds_against():
  assert el.learned_offset(-.35, True, SLOW, -.05) == pytest.approx(0., abs=.01)      # a left turn
  assert el.learned_offset(-.35, True, SLOW, .05) == -.35                             # a right turn
  assert el.learned_offset(-.35, True, SLOW, -.005) == -.35                           # a bend
  assert el.learned_offset(-.35, True, 40. / 3.6, -.05) == -.35
  assert el.learned_offset(-2., True, FAST, 0.) == -el.OFFSET_MAX
  assert el.learned_offset(-.35, False, FAST, 0.) == 0.


@pytest.mark.parametrize("nudgeless", [False, True])
def test_the_desire_logic_reads_and_fills_real_messages(nudgeless):
  CS, model = messaging.new_message("carState").carState, messaging.new_message("modelV2").modelV2
  model.laneLines = [{"y": [y] * 33} for y in (-5.25, -1.75, 1.75, 5.25)]
  model.laneLineProbs = [.9] * 4
  model.roadEdges = [{"y": [y] * 33} for y in (-9., 9.)]
  model.meta.desireState = [1.] + [0.] * 7
  toggles = N(nudgeless=nudgeless, equinox_lane_change_low_speed=30, equinox_turn_desire=True, lane_change_delay=1., lane_detection_width=4.)
  helper = EquinoxDesireHelper()
  CS.vEgo = FAST
  seen = set()
  for frame in range(200):
    CS.leftBlinker = frame > 20
    helper.update_frogpilot(CS, True, 0., model, toggles, lat_engaged=True)
    sent = messaging.new_message("equinoxModel")
    helper.fill(sent.equinoxModel)
    seen.add(int(sent.equinoxModel.equinoxDesire))
  assert (log.Desire.laneChangeLeft in seen) == nudgeless
  assert sent.equinoxModel.equinoxLaneChangeActive


def test_lateral_engaged_follows_openpilot_or_always_on_lateral():
  sm = {"selfdriveState": N(active=True), "equinoxCarState": N(equinoxLateralAllowed=False, equinoxLateralActive=False)}
  always, plain = N(alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL), N(alternativeExperience=0)
  assert lateral_engaged(sm, plain) and not lateral_engaged(sm, always)
  sm["equinoxCarState"].equinoxLateralAllowed = True
  assert lateral_engaged(sm, always)
  sm["selfdriveState"].active = False
  assert not lateral_engaged(sm, plain) and not lateral_engaged(sm, always)
  sm["equinoxCarState"].equinoxLateralActive = True
  assert lateral_engaged(sm, always)


@pytest.mark.parametrize("desire", [LEFT, RIGHT])
def test_far_from_a_turn_the_car_may_still_follow_its_lane(desire):
  """The lane bends the other way: until the turn is near, by the navigation or by where the car turned here before, it may, a little."""
  own, away = (1, 1.) if desire == LEFT else (2, -1.)

  def bent(start=0, left=0., atc_type="none", dist=0., fresh=True):
    loop = Loop()
    navi = loop.sm["equinoxNavi"]
    navi.turnMemoryStart, navi.turnMemoryDist, navi.atcType, navi.xDistToTurn = start, left, atc_type, dist
    loop.sm.recv_time["equinoxNavi"] = time.monotonic() + (60. if fresh else -60.)
    with mock.patch.object(el.time, "monotonic", lambda: loop.sm.recv_time["equinoxNavi"] + (0. if fresh else 60.)):
      loop.turn(desire)
      return loop.drive(2., SLOW, .03 * away).actuators.curvature * away * SLOW ** 2

  far = pytest.approx(TURN_FAR_LAT_ACCEL, rel=.02)
  none = pytest.approx(0., abs=1e-6)
  assert bent(own + 4, 25.) == far                                         # on the way to the place
  assert bent(own + 4, 25., fresh=False) == none                           # the receiver has stopped
  assert bent(own + 4, 5.) == none                                         # at the place
  for start in (0, own + 6, 3 - own + 4):                                  # no corner, only told, the other side's
    assert bent(start, 25.) == none
  kind = "turn left" if desire == LEFT else "turn right"
  assert bent(own, 25., kind, 60.) == far and bent(own, 5., kind, 60.) == none
  assert bent(0, 0., kind, 60.) == far and bent(0, 0., kind, 5.) == none


@pytest.mark.parametrize("ready, dist, helped", [(True, 30., True), (False, 30., False), (True, 400., False)])
def test_never_against_a_push_into_the_announced_turn(ready, dist, helped):
  """The plan goes right, the driver pushes left before the turn desire is there."""
  loop = Loop()
  loop.sm["equinoxModel"].equinoxTurnAutoReady = ready
  loop.sm["equinoxNavi"].atcType, loop.sm["equinoxNavi"].xDistToTurn = "turn left", dist
  loop.sm.recv_time["equinoxNavi"] = 1.
  with mock.patch.object(el.time, "monotonic", lambda: 1.1):
    assert (loop.drive(1., SLOW, .02, steeringTorque=2.).actuators.torque >= 0.) == helped


def openpilots_own():
  """The command without turn_response."""
  return mock.patch.object(el.EquinoxLateral, "turn_response", lambda self, CS, steer, *args: steer)


@pytest.mark.parametrize("side", [-1., 1.])
def test_a_wheel_the_driver_turned_ahead_of_the_plan_is_not_pushed_back(side):
  """No turn desire, as with the blinker alone: the help of equinox_turn_help.py is not there."""
  lead = {"v": SLOW, "curvature": side * .03, "steeringAngleDeg": -side * 150.}
  def let_go(seconds):
    loop = Loop()
    loop.drive(.5, steeringTorque=-side * 1.5, steeringPressed=True, **lead)
    held = loop.c.equinox_lateral.hand_s
    return loop.drive(seconds, **lead).actuators.torque * -side, held
  with openpilots_own():
    assert let_go(.1)[0] < -.5
  torque, held = let_go(.1)
  assert torque > 0. and held == el.HAND_S
  assert let_go(el.HAND_S + .5)[0] < -.5        # far past the plan and no hand for a while: back to it


@pytest.mark.parametrize("side", [-1., 1.])
def test_a_little_ahead_of_the_plan_is_left_alone_in_a_turn(side):
  plan = {"v": SLOW, "curvature": side * .03, "steeringAngleDeg": -side * 90.}
  loop = Loop()
  torque = loop.drive(1., **plan).actuators.torque * -side
  ahead = loop.c.curvature / (side * .03)
  assert 1. < ahead < el.AHEAD[0]
  with openpilots_own():
    assert torque > Loop().drive(1., **plan).actuators.torque * -side
  assert torque > 0.


@pytest.mark.parametrize("side", [-1., 1.])
def test_a_tightening_turn_is_steered_by_the_plan_of_now(side):
  def tighten():
    loop = Loop()
    loop.sm["lateralDelay"].lateralDelay = .3
    loop.drive(1., SLOW, side * .025, steeringAngleDeg=-side * 90.)
    for n in range(30):
      CC = loop.drive(.01, SLOW, side * (.025 + .0004 * n), steeringAngleDeg=-side * 90.)
    return CC.actuators.torque * -side
  with openpilots_own():
    late = tighten()
  assert tighten() > late + .2


@pytest.mark.parametrize("v, curvature", [(FAST, .003), (40. / 3.6, .03), (SLOW, .009), (4. / 3.6, .05)])
def test_outside_junction_turns_the_controller_is_openpilots(v, curvature):
  def steer():
    loop = Loop()
    loop.drive(.5, v, curvature, steeringAngleDeg=-30., steeringTorque=-1.5, steeringPressed=True)
    return loop.drive(.5, v, curvature, steeringAngleDeg=-30.).actuators.torque
  own = steer()
  with openpilots_own():
    assert steer() == own


TestEquinoxLateral = pytest.collect(globals())
