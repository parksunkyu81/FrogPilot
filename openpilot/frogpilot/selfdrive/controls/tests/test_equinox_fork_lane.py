"""The exit lane that opens on the right just before a right fork: the driver's blinker alone moves the car into it (FORK_OPEN_* in equinox_desire.py)."""
from types import SimpleNamespace

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_atc as atc
from openpilot.frogpilot.selfdrive.controls.lib import equinox_desire as ed

State = log.LaneChangeState
TOGGLES = SimpleNamespace(lane_changes=True, nudgeless=True, equinox_lane_change_low_speed=40, equinox_turn_desire=True)
WALL, SHOULDER, LANE = (.7, .97, .02), (2.7, .97, .02), (2.6, .5, .05)      # the road edge beyond our line, that line's probability, the outer line's


def line(y):
  return SimpleNamespace(x=[float(i * 5) for i in range(33)], y=[y] * 33)


class Car:
  def __init__(self, dist, atc_type="fork right", v_kph=45.):
    self.dh, self.dist, self.atc_type, self.v = ed.EquinoxDesireHelper(), dist, atc_type, v_kph / 3.6
    self.left = atc_type.endswith("left")
    self.drive(1., WALL, blinker=False)

  def drive(self, seconds, view, blinker=True, beside=False):
    """True if the lane change began."""
    edge, near, outer = view
    sign, probs = (-1. if self.left else 1.), [.02, .97, near, outer] if not self.left else [outer, near, .97, .02]
    lines = sorted((-sign * 5.2, -sign * 1.7, sign * 1.7, sign * 4.2))
    edges = sorted((-sign * 9., sign * (1.7 + edge)))
    md = SimpleNamespace(laneLines=[line(y) for y in lines], laneLineProbs=probs, roadEdges=[line(y) for y in edges], position=line(0.),
                         meta=SimpleNamespace(desireState=[1.] + [0.] * 7))
    began = False
    for _ in range(round(seconds / DT_MDL)):
      CS = SimpleNamespace(vEgo=self.v, aEgo=0., leftBlinker=blinker and self.left, rightBlinker=blinker and not self.left, steeringPressed=False,
                           steeringTorque=0., steeringAngleDeg=0., leftBlindspot=beside and self.left, rightBlindspot=beside and not self.left)
      self.dh.update_frogpilot(CS, True, 1., md, TOGGLES, self.atc_type, self.dist, lat_engaged=True)
      self.dist -= self.v * DT_MDL
      began |= self.dh.lane_change_state == State.laneChangeStarting
    return began


def test_the_blinker_moves_the_car_as_the_lane_opens():
  car = Car(95.)
  assert not car.drive(2.5, WALL)
  assert car.dist < ed.ATC_FORK_NO_LANE_CHANGE_M
  assert car.drive(.6, LANE)


def test_the_outer_line_seen_is_a_lane_too():
  car = Car(95.)
  assert not car.drive(2.5, WALL)
  assert car.drive(.6, (2.6, .97, .7))


def test_a_blinker_put_on_late_counts_too():
  car = Car(60.)
  assert car.dist < ed.ATC_FORK_NO_LANE_CHANGE_M
  assert not car.drive(ed.ATC_TAP_S - .1, LANE)
  assert car.drive(.5, LANE)


@pytest.mark.parametrize("view", [WALL, SHOULDER, (.7, .3, .02)])
def test_no_lane_no_start(view):
  assert not Car(85.).drive(4., view)


def test_nothing_without_the_blinker_or_for_a_flicker():
  assert not Car(75.).drive(3., LANE, blinker=False)
  car = Car(80.)
  car.drive(1., WALL)
  assert not car.drive(.1, LANE) and not car.drive(1., WALL)


def test_a_car_beside_holds_it():
  car = Car(90.)
  assert not car.drive(2., LANE, beside=True)
  assert car.dh.hold_reason == ed.HOLD_SIDE_CAR


def test_too_late_for_a_change():
  car = Car(25.)
  assert car.dist < ed.FORK_OPEN_NEAR_M + 1.
  assert not car.drive(1., LANE)


def test_one_lane_for_one_blinker():
  car = Car(95.)
  car.drive(2., WALL)
  assert car.drive(.8, LANE)
  assert car.dh.atc_tap_used


@pytest.mark.parametrize("atc_type", ["fork left", "fork right canceled", "atc right", "turn right"])
def test_only_a_right_fork(atc_type):
  car = Car(85., atc_type)
  assert not car.drive(1.5, WALL) and not car.drive(1.5, LANE)


def test_the_wait_tells_that_a_push_moves_the_car():
  car = Car(75.)
  car.drive(1., WALL)
  assert car.dist < ed.ATC_FORK_NO_LANE_CHANGE_M and car.dh.hold_reason == ed.HOLD_NO_ROOM
  assert atc.prompt_line2(False, True, car.dh.hold_reason, False, car.dh.auto_start_pending, fork_push=True) == atc.LINE2_FORK_PUSH


def test_the_guide_of_a_fork_comes_in_time():
  guide = atc.AtcLaneGuide()
  assert guide.trigger_m(20. / 3.6, fork=True) == guide.trigger_m(50. / 3.6, fork=True) == guide.FORK_PROMPT_MIN_M
  assert guide.trigger_m(30.) == guide.trigger_m(30., fork=True) == guide.PROMPT_MAX_M
  assert guide.trigger_m(20. / 3.6) == guide.PROMPT_MIN_M                      # a turn as before


TestEquinoxForkLane = pytest.collect(globals())
