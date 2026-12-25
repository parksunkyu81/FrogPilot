"""ATC turn desire: the turns the car made without it on 2026-12-21..25 (ATC_TURN_WHEEL_* .. TURN_RESUME_* in equinox_desire.py)."""
from types import SimpleNamespace

import pytest

from cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.controls.lib import equinox_desire as ed

LaneChangeState = log.LaneChangeState
SIDES = [1., -1.]      # + left, - right, as steeringAngleDeg and steeringTorque
TOGGLES = SimpleNamespace(lane_changes=True, nudgeless=True, equinox_lane_change_low_speed=40, equinox_turn_desire=True)


def line(y):
  return SimpleNamespace(x=[float(i * 5) for i in range(33)], y=[y] * 33)


def model(last_lane=False):
  outer = .05 if last_lane else .9
  edge = 2.6 if last_lane else 9.
  return SimpleNamespace(laneLines=[line(-5.2), line(-1.7), line(1.7), line(5.2)], laneLineProbs=[outer, .9, .9, outer],
                         roadEdges=[line(-edge), line(edge)], position=line(0.), meta=SimpleNamespace(desireState=[1.] + [0.] * 7))


class Car:
  """One side's turn: wheel and torque are + toward it; the distance falls with the speed."""
  def __init__(self, side, dist, atc="turn", last_lane=False):
    self.dh = ed.EquinoxDesireHelper()
    self.side, self.dist, self.atc, self.last_lane = side, dist, atc, last_lane

  @property
  def turn(self):
    return ed.TURN_LEFT if self.side > 0 else ed.TURN_RIGHT

  def drive(self, seconds, v_kph, wheel=0., torque=0., blinker=True, lat=None, engaged=True):
    """Steps until the turn desire is out or the time is over; True if it came."""
    seen = False
    for _ in range(round(seconds / DT_MDL)):
      left = self.side > 0
      CS = SimpleNamespace(vEgo=v_kph / 3.6, aEgo=0., leftBlinker=blinker and left, rightBlinker=blinker and not left,
                           steeringPressed=abs(torque) >= 1., steeringTorque=torque * self.side, steeringAngleDeg=wheel * self.side,
                           leftBlindspot=False, rightBlindspot=False)
      kind = f"{self.atc} {'left' if left else 'right'}" if self.atc != "none" else "none"
      self.dh.update_frogpilot(CS, v_kph >= 10. if lat is None else lat, 1., model(self.last_lane), TOGGLES, kind, self.dist,
                               lat_engaged=engaged)
      self.dist -= v_kph / 3.6 * DT_MDL
      seen |= self.dh.turn_latched == self.turn
    return seen


# ── a lane change toward the turn is under way ──

def changing_lane(side, dist):
  car = Car(side, 0., atc="none")
  car.drive(1., 25., blinker=False)
  car.drive(1., 25., torque=1.5)
  assert car.dh.lane_change_state == LaneChangeState.laneChangeStarting
  car.atc, car.dist = "atc", dist
  return car


@pytest.mark.parametrize("side", SIDES)
def test_lane_change_becomes_the_turn_with_the_wheel(side):
  car = changing_lane(side, 57.)
  assert not car.drive(0.5, 25., wheel=15.)
  car.atc = "turn"
  assert car.drive(0.4, 25., wheel=60.)
  assert car.dh.lane_change_state == LaneChangeState.off and car.dh.lane_change_ll_prob == 1.0


@pytest.mark.parametrize("side", SIDES)
def test_lane_change_becomes_the_turn_at_the_point(side):
  car = changing_lane(side, 50.)
  car.atc = "turn"
  near = ed.turn_start_m(25. / 3.6, right=side < 0)
  while car.dist > near + 0.5:
    assert not car.drive(DT_MDL, 25., wheel=5.)
  assert car.drive(0.3, 25., wheel=5.)


@pytest.mark.parametrize("side", SIDES)
def test_wheel_in_the_turn_needs_no_distance_but_these(side):
  def started(wheel=60., dist=45., v_kph=20., torque=0., blinker=True, straight=True):
    car = Car(side, 0., atc="none")
    car.drive(1.5, v_kph, wheel=0. if straight else wheel, blinker=False)
    car.atc, car.dist = "atc", dist + 1.
    if straight:
      car.drive(0.1, v_kph, blinker=False)
    car.dist = dist
    return car.drive(0.4, v_kph, wheel=wheel, torque=torque, blinker=blinker)
  assert started()
  assert not started(wheel=40.)
  assert not started(dist=70.)
  assert not started(v_kph=32.)
  assert not started(torque=-1.5)       # held back
  assert not started(blinker=False)
  assert not started(straight=False)    # the wheel still in the last turn as this one comes up


# ── the road bends the other way ──

@pytest.mark.parametrize("side", SIDES)
def test_last_lane_start_waits_in_a_bend_the_other_way(side):
  car = Car(side, 50., last_lane=True)
  assert Car(side, 50., last_lane=True).drive(0.5, 19.)
  near = ed.turn_start_m(19. / 3.6, right=side < 0)
  while car.dist > near + 0.5:
    assert not car.drive(DT_MDL, 19., wheel=-90.)
  assert car.drive(0.5, 19., wheel=-5.)


# ── moving off right before the turn ──

@pytest.mark.parametrize("side", SIDES)
def test_turn_starts_as_the_car_moves_off(side):
  car = Car(side, 14.)
  assert not car.drive(3., 0.)                    # waiting at the line: nothing yet
  assert car.drive(0.2, 4.)
  assert car.drive(1., 8.) and car.dh.desire == car.turn


@pytest.mark.parametrize("side", SIDES)
def test_nothing_else_starts_below_the_steering_speed(side):
  assert not Car(side, 14.).drive(1., 8., engaged=False)       # steering off
  assert not Car(side, 14.).drive(1., 8., blinker=False)
  assert not Car(side, 35.).drive(1., 8.)                      # not there yet
  assert not Car(side, 14., atc="atc").drive(1., 8.)           # the pre-turn lane stage
  car = Car(side, 0., atc="none")
  car.drive(1., 8., torque=1.5)
  assert car.dh.lane_change_state == LaneChangeState.off and car.dh.turn_latched == ed.TURN_NONE


# ── a swing the other way before the turn ──

@pytest.mark.parametrize("side", SIDES)
def test_swing_below_the_steering_speed_cancels_nothing(side):
  car = Car(side, 15.)
  assert car.drive(0.5, 5.)
  car.drive(0.6, 9., wheel=-15., torque=-1.5)
  car.drive(0.2, 11., wheel=-4., torque=-1.2)     # still pressing as steering comes on
  assert car.dh.turn_latched == car.turn


@pytest.mark.parametrize("side", SIDES)
def test_blinker_off_and_steering_away_still_cancels(side):
  car = Car(side, 15.)
  assert car.drive(0.5, 5.)
  car.drive(0.5, 5., wheel=-30., torque=-1.5, blinker=False)
  assert car.dh.turn_latched == ed.TURN_NONE and car.dh.turn_end_reason == "cancel"


def cancelled(side):
  car = Car(side, 24.)
  assert car.drive(0.5, 16.)
  car.drive(0.4, 16., wheel=-14., torque=-1.7)
  assert car.dh.turn_cancel_lock and car.dh.turn_latched == ed.TURN_NONE
  return car


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("wheel,torque", [(30., 0.), (5., 1.5)])
def test_cancelled_turn_comes_back_with_the_wheel(side, wheel, torque):
  car = cancelled(side)
  assert not car.drive(0.5, 14., wheel=-5.)
  assert car.drive(0.4, 14., wheel=wheel, torque=torque)


@pytest.mark.parametrize("side", SIDES)
def test_cancelled_turn_stays_off_otherwise(side):
  assert not cancelled(side).drive(2., 14.)                              # straight on
  assert not cancelled(side).drive(2., 14., wheel=-25., torque=1.2)      # only letting the wheel back
  assert not cancelled(side).drive(2., 14., wheel=30., torque=-1.5)      # still pushing back
  assert not cancelled(side).drive(2., 14., wheel=30., blinker=False)


# ── right after a finished turn ──

def finished(side):
  car = Car(side, 20.)
  car.drive(0.5, 15.)
  while car.dh.turn_latched:
    car.drive(DT_MDL, 15., wheel=200.)
  assert car.dh.turn_end_reason == "done"
  return car


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("off_s,again", [(3., True), (1., False)])
def test_fresh_blinker_after_a_turn_is_a_new_turn(side, off_s, again):
  car = finished(side)
  car.dh.turn_point_left = 60.      # no new navigation point to go by: the blinker alone decides
  car.dist = 40.
  car.drive(off_s, 15., blinker=False)
  car.dist = 10.
  assert car.drive(0.5, 15.) == again


@pytest.mark.parametrize("side", SIDES)
def test_late_point_distance_after_a_turn_is_not_a_new_point(side):
  car = finished(side)
  car.dh.turn_point_left = -30.
  car.dist = 3.
  assert not car.drive(0.5, 15.)
