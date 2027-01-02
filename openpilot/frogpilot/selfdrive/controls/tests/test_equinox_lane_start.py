"""What the driver's own push may start: lane changes on the drive of 2026-12-29 the car had held back (0000005e at 882,
1139 and 1252 s; SLOW_BLINKER_*, ATC_TURN_PUSH_NO_LANE_CHANGE_M, ATC_FORK_PUSH_SPEED_MIN in equinox_desire.py)."""
from types import SimpleNamespace

from openpilot.frogpilot.common.tests import equinox_cases as pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_desire as ed

State = log.LaneChangeState
SIDES = [1., -1.]      # + left, - right
TOGGLES = SimpleNamespace(lane_changes=True, nudgeless=True, equinox_lane_change_low_speed=40, equinox_turn_desire=True)


def line(y):
  return SimpleNamespace(x=[float(i * 5) for i in range(33)], y=[y] * 33)


def model(moved=0.):
  """moved: metres the car is off the middle of its lane, + to the left."""
  return SimpleNamespace(laneLines=[line(y + moved) for y in (-5.2, -1.7, 1.7, 5.2)], laneLineProbs=[.9] * 4, roadEdges=[line(-9.), line(9.)],
                         position=line(0.), meta=SimpleNamespace(desireState=[1.] + [0.] * 7))


class Car:
  """The side's own signs: wheel and torque are + toward it."""
  def __init__(self, side, atc="none", dist=0.):
    self.dh, self.side, self.atc, self.dist = ed.EquinoxDesireHelper(), side, atc, dist
    self.drive(1., 30. if atc != "none" else 7., blinker=False)

  def drive(self, seconds, v_kph, wheel=0., torque=0., blinker=True, beside=False, moved=0.):
    """True if the lane change began."""
    began, left = False, self.side > 0
    for _ in range(round(seconds / DT_MDL)):
      CS = SimpleNamespace(vEgo=v_kph / 3.6, aEgo=0., leftBlinker=blinker and left, rightBlinker=blinker and not left,
                           steeringPressed=abs(torque) >= 1., steeringTorque=torque * self.side, steeringAngleDeg=wheel * self.side,
                           leftBlindspot=beside and left, rightBlindspot=beside and not left)
      atc = f"{self.atc} {'left' if left else 'right'}" if self.atc != "none" else "none"
      self.dh.update_frogpilot(CS, v_kph >= 10., 1., model(moved * self.side), TOGGLES, atc, self.dist, lat_engaged=True)
      if self.atc != "none":
        self.dist -= v_kph / 3.6 * DT_MDL
      began |= self.dh.lane_change_state in (State.laneChangeStarting, State.laneChangeFinishing)
    return began


# ── the blinker put on below 10 km/h, no navigation ──

@pytest.mark.parametrize("side", SIDES)
def test_blinker_from_below_the_minimum_counts_over_it(side):
  car = Car(side)
  assert not car.drive(1., 7., torque=1.5)
  assert not car.drive(.5, 14.)                  # the push starts it, not the speed
  assert car.dh.lane_change_state == State.preLaneChange
  assert car.drive(.3, 14., torque=1.5)


@pytest.mark.parametrize("side", SIDES)
def test_blinker_held_long_at_a_stop_is_no_lane_change(side):
  car = Car(side)
  car.drive(ed.SLOW_BLINKER_MAX_S + .2, 0.)
  assert not car.drive(3., 14., torque=1.5)


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("way", [1., -1.])
def test_wheel_turned_far_is_no_lane_change(side, way):
  car = Car(side)
  car.drive(1., 7.)
  assert not car.drive(.2, 26., wheel=way * (ed.SLOW_BLINKER_MAX_WHEEL_DEG + 5.), torque=1.5)


@pytest.mark.parametrize("side", SIDES)
def test_slow_blinker_waits_only_so_long(side):
  car = Car(side)
  car.drive(1., 7.)
  assert not car.drive(ed.SLOW_BLINKER_MAX_S, 14.)
  assert car.dh.lane_change_state == State.off
  assert not car.drive(2., 14., torque=1.5)


@pytest.mark.parametrize("side", SIDES)
def test_blinker_put_on_over_the_minimum_waits_as_before(side):
  car = Car(side)
  car.drive(1., 14., blinker=False)
  assert not car.drive(ed.SLOW_BLINKER_MAX_S + 4., 14.)
  assert car.drive(.3, 14., torque=1.5)


@pytest.mark.parametrize("side", SIDES)
def test_car_beside_holds_the_slow_blinker_too(side):
  car = Car(side)
  car.drive(.5, 7., beside=True)
  assert not car.drive(.5, 14., torque=1.5, beside=True)
  assert not car.drive(ed.BSM_HOLD_S - .2, 14., torque=1.5)
  assert car.drive(.5, 14., torque=1.5)


# ── the push toward a navigation turn ──

@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("dist, starts", [(95., True), (80., True), (69., False)])
def test_push_toward_the_turn(side, dist, starts):
  car = Car(side, "atc", dist + 9.)               # Car() drives 1 s at 30 km/h
  assert car.drive(.5, 20., torque=1.5, moved=.6) == starts


@pytest.mark.parametrize("side", SIDES)
def test_near_a_left_turn_the_car_has_to_move_over_first(side):
  """The left line there may be the centre line."""
  car = Car(side, "atc", 104.)
  assert car.drive(.5, 20., torque=1.5, moved=.4) == (side < 0)
  assert car.drive(.5, 20., torque=1.5, moved=.6) or side < 0
  assert Car(side, "atc", 150.).drive(.5, 20., torque=1.5)      # further out as before


@pytest.mark.parametrize("side", SIDES)
def test_blinker_alone_starts_nothing_near_the_turn(side):
  car = Car(side, "atc", 104.)
  assert not car.drive(3., 25.)


@pytest.mark.parametrize("side", SIDES)
def test_car_beside_holds_the_push_toward_the_turn(side):
  car = Car(side, "atc", 104.)
  assert not car.drive(1., 25., torque=1.5, beside=True, moved=.6)


@pytest.mark.parametrize("side", SIDES)
def test_lane_change_near_the_turn_still_gives_way_to_it(side):
  car = Car(side, "atc", 84.)
  assert car.drive(.5, 25., torque=1.5, moved=.6)
  car.atc = "turn"
  while car.dist > ed.turn_start_m(25. / 3.6, right=side < 0) - 2.:
    car.drive(DT_MDL, 25.)
  assert car.dh.turn_latched == (ed.TURN_LEFT if side > 0 else ed.TURN_RIGHT)


# ── the push toward a fork ──

@pytest.mark.parametrize("side", SIDES)
def test_push_toward_the_fork_in_slow_traffic(side):
  car = Car(side, "fork", 200.)
  assert not car.drive(1., 12.)                   # the blinker alone still needs 15 km/h
  assert not car.drive(.5, 12., torque=1.5, beside=True)
  assert not car.drive(.5, 9., torque=1.5)
  car = Car(side, "fork", 200.)
  car.drive(1., 12.)
  assert car.drive(.5, 12., torque=1.5)


TestEquinoxLaneStart = pytest.collect(globals())
