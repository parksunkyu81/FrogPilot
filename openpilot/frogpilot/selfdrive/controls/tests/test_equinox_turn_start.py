"""ATC turn desire: the turns the car made without it on 2026-12-21..25 (ATC_TURN_WHEEL_* .. TURN_RESUME_* in equinox_desire.py)."""
from types import SimpleNamespace

from openpilot.frogpilot.common.tests import equinox_cases as pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_desire as ed

LaneChangeState = log.LaneChangeState
SIDES = [1., -1.]      # + left, - right, as steeringAngleDeg and steeringTorque
TOGGLES = SimpleNamespace(lane_changes=True, nudgeless=True, equinox_lane_change_low_speed=40, equinox_turn_desire=True)


def line(y):
  return SimpleNamespace(x=[float(i * 5) for i in range(33)], y=[y] * 33)


def model(last_lane=False, crossing=False, path_y=0.):
  """crossing: the lane lines end. path_y: where the model's path goes, + to the right."""
  outer, inner = .05 if last_lane or crossing else .9, .1 if crossing else .9
  edge = 2.6 if last_lane else 9.
  return SimpleNamespace(laneLines=[line(-5.2), line(-1.7), line(1.7), line(5.2)], laneLineProbs=[outer, inner, inner, outer],
                         roadEdges=[line(-edge), line(edge)], position=line(path_y), meta=SimpleNamespace(desireState=[1.] + [0.] * 7))


class Car:
  """One side's turn: wheel and torque are + toward it; the distance falls with the speed."""
  def __init__(self, side, dist, atc="turn", last_lane=False):
    self.dh = ed.EquinoxDesireHelper()
    self.side, self.dist, self.atc, self.last_lane = side, dist, atc, last_lane
    self.memory = 0                           # equinoxNavi.turnMemoryStart
    self.crossing, self.bend = False, 0.      # what the camera sees; bend: the path's metres toward the turn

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
      self.dh.update_frogpilot(CS, v_kph >= 10. if lat is None else lat, 1.,
                               model(self.last_lane, self.crossing, -self.bend * self.side), TOGGLES, kind, self.dist,
                               lat_engaged=engaged, turn_memory=self.memory)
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


@pytest.mark.parametrize("side", SIDES)
def test_push_into_the_turn_starts_it_sooner(side):
  def started(wheel=30., torque=1.5, dist=37., blinker=True):
    car = Car(side, dist + 1.)
    car.drive(1., 12., blinker=False)      # until the lanes are seen: before that the side reads as open road
    car.dist = dist
    return car.drive(0.4, 12., wheel=wheel, torque=torque, blinker=blinker)
  assert started()
  assert not started(torque=0.)          # the wheel alone: ATC_TURN_WHEEL_DEG
  assert not started(torque=-1.5)
  assert not started(wheel=15.)
  assert not started(dist=45.)
  assert not started(blinker=False)


# ── the navigation passes its point before the corner ──

def point_passed(side, travel_m=30., made=False):
  """The point goes by with the car still going straight (00000051 1316 and 1330 s), then travel_m to the corner."""
  car = Car(side, 6., last_lane=True)
  car.drive(1., 20., blinker=False)
  if made:
    car.drive(DT_MDL, 20., wheel=60., blinker=False)
  car.atc, car.dist = "none", 0.
  car.drive(DT_MDL, 20., wheel=60. if made else 0., blinker=False)
  car.drive(travel_m / (20. / 3.6), 20., blinker=False)
  assert car.dh.turn_latched == ed.TURN_NONE
  return car


@pytest.mark.parametrize("side", SIDES)
def test_turn_past_its_point_starts_with_the_drivers_push(side):
  car = point_passed(side)
  assert not car.drive(1., 20.)                                  # the blinker alone: the corner is not known
  assert car.drive(0.4, 27., wheel=30., torque=1.5)
  assert car.dh.turn_by_driver and car.dh.passed_side == ed.BLINKER_NONE      # used up


@pytest.mark.parametrize("side", SIDES)
def test_turn_past_its_point_needs_the_driver_and_the_point(side):
  for kw in ({"wheel": 30.}, {"wheel": 15., "torque": 1.5}, {"wheel": 30., "torque": -1.5},
             {"wheel": 30., "torque": 1.5, "blinker": False}):
    assert not point_passed(side).drive(0.4, 20., **kw), kw
  assert not point_passed(side).drive(0.4, 32., wheel=30., torque=1.5)                  # too fast
  assert not point_passed(side, travel_m=70.).drive(0.4, 20., wheel=30., torque=1.5)    # too far past
  assert not point_passed(side, made=True).drive(0.4, 20., wheel=30., torque=1.5)       # it was being made at the point
  car = point_passed(side)
  car.side = -side                                                                      # the other way: not that turn
  assert not car.drive(0.4, 20., wheel=30., torque=1.5)


# ── the camera sees the turn ──

VIEWS = [{"crossing": True}, {"bend": 3.}]


def look(car, **view):
  car.crossing, car.bend = view.get("crossing", False), view.get("bend", 0.)
  return car


def coming_up(side, dist=48., v_kph=34.):
  """dist before a turn, further out than turn_start_m(v), the blinker on for 1 s in a marked lane (00000052 351 s)."""
  car = Car(side, dist + 2. * v_kph / 3.6, atc="atc")
  car.drive(1., v_kph, blinker=False)      # until the lanes are seen: before that the side reads as open road
  assert not car.drive(1., v_kph)
  return car


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("view", VIEWS)
def test_turn_starts_when_the_camera_sees_it(side, view):
  car = look(coming_up(side), **view)
  assert not car.drive(0.2, 34., wheel=5.)           # a moment is not enough
  assert car.drive(0.1, 34., wheel=5.)
  assert not car.dh.turn_by_driver
  car.drive(1., 34., wheel=20.)
  assert car.dh.turn_latched == car.turn             # and stays


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("view", VIEWS)
def test_camera_alone_starts_nothing(side, view):
  for kw in ({}, {"wheel": -10.}, {"wheel": 5., "torque": -1.5}, {"wheel": 5., "blinker": False}):
    assert not look(coming_up(side), **view).drive(0.5, 34., **kw), kw
  assert not look(coming_up(side, dist=80.), **view).drive(0.5, 34., wheel=5.)               # too far out
  assert not look(coming_up(side, v_kph=12.), **view).drive(0.5, 12., wheel=5.)              # coasting to the stop line
  assert not look(coming_up(side, v_kph=39.), **view).drive(0.5, 39., wheel=5.)              # too fast
  assert not coming_up(side).drive(0.5, 34., wheel=5.)                                       # nothing to see
  car = Car(side, 0., atc="none")                                                            # no navigation turn
  car.drive(1., 25., blinker=False)
  car.drive(1., 25.)
  assert not look(car, **view).drive(0.5, 25., wheel=5.)


@pytest.mark.parametrize("side", SIDES)
def test_path_the_other_way_and_road_without_lines_are_no_turn(side):
  assert not look(coming_up(side), bend=-3.).drive(0.5, 34., wheel=5.)
  car = Car(side, 62., atc="atc")
  car.drive(1., 34., blinker=False)
  assert not look(car, crossing=True).drive(0.8, 34., wheel=5.)      # no line seen since the blinker came on


@pytest.mark.parametrize("side", SIDES)
def test_push_back_holds_the_camera_off_for_a_while(side):
  def pushed_back(atc):
    car = look(coming_up(side, dist=58., v_kph=20.), bend=3.)
    car.atc = atc
    assert not car.drive(0.3, 20., wheel=5., torque=-1.5)
    assert not car.drive(0.9, 20., wheel=5.)
    return car.drive(0.5, 20., wheel=5.)
  assert pushed_back("turn")
  assert not pushed_back("atc")      # in the lane stage a push back is final until the blinker goes off (blinker_ignore)


@pytest.mark.parametrize("side", SIDES)
def test_lane_change_becomes_the_turn_when_the_camera_sees_it(side):
  """0000004e 284 s: the instruction comes with the lane change under way."""
  car = look(changing_lane(side, 57.), bend=3.)
  assert car.drive(0.4, 26., wheel=13.)
  assert car.dh.lane_change_state == LaneChangeState.off and car.dh.lane_change_ll_prob == 1.0


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("view", VIEWS)
def test_turn_past_its_point_starts_when_the_camera_sees_it(side, view):
  car = point_passed(side)
  assert not car.drive(1., 20.)
  assert look(car, **view).drive(0.4, 25., wheel=5.) and car.dh.turn_by_driver
  car = point_passed(side, travel_m=70.)
  car.drive(1., 20.)
  assert not look(car, **view).drive(0.4, 25., wheel=5.)   # too far past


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
def test_turn_starts_standing_with_the_wheel_turned_into_it(side):
  def waiting(dist=15.3):
    car = Car(side, dist)
    assert not car.drive(3., 0.)
    return car
  car = waiting()
  assert car.drive(0.4, 0., wheel=60., torque=1.5)
  car.drive(1., 5., wheel=200., torque=1.5)
  assert car.dh.turn_latched == car.turn
  assert not waiting().drive(1., 0., wheel=30., torque=1.5)
  assert not waiting().drive(1., 0., wheel=60.)                                # no hand on it
  assert not waiting().drive(1., 0., wheel=60., torque=1.5, blinker=False)
  assert not waiting().drive(1., 0., wheel=60., torque=1.5, engaged=False)
  assert not waiting(dist=50.).drive(1., 0., wheel=60., torque=1.5)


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


# ── a lane change the other way on the approach ──

def moved_away(side, atc="atc"):
  """The other blinker for 3 s, 165 m before the turn (00000056 508-514 s), then off until 45 m."""
  car = Car(-side, 0., atc="none")
  kind = f"{atc} {'left' if side > 0 else 'right'}"
  for blinker in (False, True, False):
    for _ in range(round((3. if blinker else 1.) / DT_MDL)):
      CS = SimpleNamespace(vEgo=24. / 3.6, aEgo=0., leftBlinker=blinker and side < 0, rightBlinker=blinker and side > 0,
                           steeringPressed=False, steeringTorque=0., steeringAngleDeg=0., leftBlindspot=False, rightBlindspot=False)
      car.dh.update_frogpilot(CS, True, 1., model(), TOGGLES, kind, 165., lat_engaged=True)
      assert car.dh.turn_latched == ed.TURN_NONE
  assert car.dh.atc_active == 2
  car.side, car.atc, car.dist = side, atc, 45.
  return car


@pytest.mark.parametrize("side", SIDES)
def test_blinker_toward_the_turn_takes_back_the_cancel(side):
  car = moved_away(side)
  car.last_lane = True
  assert not car.drive(1.5, 18., blinker=False)       # still cancelled without the driver's blinker
  assert car.dh.atc_active == 2
  assert car.drive(0.3, 18.) and not car.dh.turn_by_driver


@pytest.mark.parametrize("side", SIDES)
def test_blinker_after_a_cancel_waits_for_the_point_from_an_inner_lane(side):
  car = moved_away(side)
  car.atc = "turn"
  near = ed.turn_start_m(18. / 3.6, right=side < 0)
  while car.dist > near + 0.5:
    assert not car.drive(DT_MDL, 18.)
  assert car.drive(0.3, 18.)


@pytest.mark.parametrize("side", SIDES)
def test_fork_stays_cancelled_after_the_other_blinker(side):
  car = moved_away(side, atc="fork")
  car.drive(0.5, 18.)
  assert car.dh.atc_active == 2


# ── the navigation moved on before the cancelled turn was made ──

def cancelled_then_moved_on(side):
  """Cancelled, stopped at the light with the blinker on, and the navigation no longer shows the turn (00000048 737-780 s)."""
  car = cancelled(side)
  car.atc = "none"
  assert not car.drive(5., 0.)
  assert car.dh.turn_cancel_lock
  return car


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("v_kph", [4., 15.])
def test_cancelled_turn_made_by_hand_after_the_navigation_moved_on(side, v_kph):
  car = cancelled_then_moved_on(side)
  assert not car.drive(0.2, v_kph, wheel=60., torque=1.5)      # a moment is not enough
  assert car.drive(0.1, v_kph, wheel=60., torque=1.5)
  assert car.dh.turn_by_driver and not car.dh.turn_cancel_lock
  car.drive(1., 8., wheel=150., torque=1.5)
  car.drive(1., 12., wheel=150.)
  assert car.dh.turn_latched == car.turn                       # held as steering comes on
  car.drive(0.6, 12., wheel=150., blinker=False)
  assert car.dh.turn_latched == ed.TURN_NONE and car.dh.turn_end_reason == "blinker off"


@pytest.mark.parametrize("side", SIDES)
def test_cancelled_turn_stays_off_after_the_navigation_moved_on_otherwise(side):
  for v_kph, kw in ((15., {}),                                                # straight on
                    (15., {"wheel": 30., "torque": 1.5}),                     # not a turn yet
                    (15., {"wheel": 60.}),                                    # the driver does not turn it
                    (15., {"wheel": 60., "torque": -1.5}),                    # pushing back
                    (30., {"wheel": 60., "torque": 1.5}),                     # too fast for an intersection
                    (1., {"wheel": 60., "torque": 1.5}),                      # as good as standing
                    (8., {"wheel": 60., "torque": 1.5, "engaged": False}),    # steering off
                    (15., {"wheel": 60., "torque": 1.5, "blinker": False})):
    assert not cancelled_then_moved_on(side).drive(1., v_kph, **kw), (v_kph, kw)


# ── right after a finished turn ──

def cancelled_by_the_other_blinker(side):
  """The lever goes straight over to the other side: the blinker is never seen off. The car is now asked for the other turn."""
  car = Car(side, 15.)
  assert car.drive(0.5, 15.)
  car.side, dist = -side, car.dist
  car.atc = "none"
  car.drive(DT_MDL, 15.)
  assert car.dh.turn_latched == ed.TURN_NONE and car.dh.turn_cancel_lock
  car.dist = dist
  return car


@pytest.mark.parametrize("side", SIDES)
def test_lock_of_one_side_does_not_hold_the_turn_the_other_way(side):
  car = cancelled_by_the_other_blinker(side)
  car.atc, car.dist = "atc", 95.
  car.drive(0.2, 30.)
  assert not car.dh.turn_cancel_lock
  car.atc, car.dist = "turn", 30.
  assert car.drive(3., 30.)


@pytest.mark.parametrize("side", SIDES)
def test_lock_stays_while_the_cancelled_turn_is_ahead(side):
  car = cancelled_by_the_other_blinker(side)
  # the navigation still shows the cancelled turn, on the side the blinker has left
  for _ in range(40):
    CS = SimpleNamespace(vEgo=4., aEgo=0., leftBlinker=side < 0, rightBlinker=side > 0, steeringPressed=False, steeringTorque=0.,
                         steeringAngleDeg=0., leftBlindspot=False, rightBlindspot=False)
    car.dist -= 4. * DT_MDL
    car.dh.update_frogpilot(CS, True, 1., model(), TOGGLES, "turn left" if side > 0 else "turn right", max(car.dist, 1.), lat_engaged=True)
    assert car.dh.turn_cancel_lock and car.dh.turn_latched == ed.TURN_NONE
  # neither a plain road nor a turn "in preparation" ends it
  for kind in ("none", f"turn {'right' if side > 0 else 'left'} prepare"):
    car.dh.update_frogpilot(CS, True, 1., model(), TOGGLES, kind, 300., lat_engaged=True)
    assert car.dh.turn_cancel_lock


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
def test_blinker_the_other_way_after_a_turn_is_a_new_turn(side):
  """00000051 1336 s: the navigation is past its point, so only the driver's blinker and wheel tell of the next turn."""
  def after(new_side):
    car = finished(side)
    car.atc, car.dist, car.last_lane = "none", 0., True
    car.drive(0.4, 18., blinker=False)
    car.side = new_side
    assert not car.drive(1., 18.)                      # the blinker alone starts no turn
    return car.drive(0.4, 18., wheel=60., torque=1.5)
  assert after(-side)
  assert not after(side)                               # the same way: still the last turn's lever


@pytest.mark.parametrize("side", SIDES)
def test_late_point_distance_after_a_turn_is_not_a_new_point(side):
  car = finished(side)
  car.dh.turn_point_left = -30.
  car.dist = 3.
  assert not car.drive(0.5, 15.)


# ── the desire comes with the turn nearly made ──

def late_in_the_turn(side, turned_s):
  """Made by hand while the desire is held off after the last turn; the hold ends turned_s into it (00000046 304-308 s)."""
  car = finished(side)
  car.drive(1., 15.)
  for _ in range(round(turned_s / DT_MDL)):
    car.dh.turn_disable_count, car.dh.turn_rearm_new_point, car.dist = 100, False, 3.
    assert not car.drive(DT_MDL, 12., wheel=250.)
  car.dh.turn_disable_count, car.dist = 0, 3.
  assert car.drive(DT_MDL, 12., wheel=160.)
  return car


@pytest.mark.parametrize("side", SIDES)
def test_turn_latched_late_is_over_as_the_wheel_unwinds(side):
  car = late_in_the_turn(side, 3.)
  car.atc = "none"
  car.drive(0.3, 12., wheel=100.)
  assert car.dh.turn_latched == car.turn               # still turning
  car.drive(DT_MDL, 16., wheel=30.)
  assert car.dh.turn_latched == ed.TURN_NONE and car.dh.turn_end_reason == "done"
  assert not car.drive(3., 20.)


@pytest.mark.parametrize("side", SIDES)
def test_turn_latched_early_in_it_is_not_cut_short(side):
  car = late_in_the_turn(side, 0.3)
  car.drive(DT_MDL, 12., wheel=30.)
  assert car.dh.turn_latched == car.turn


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("wheel", [40., -90.])
def test_a_bend_before_the_turn_does_not_count(side, wheel):
  car = Car(side, 0., atc="none")
  car.drive(6., 20., wheel=wheel, blinker=False)
  car.atc, car.dist = "turn", 12.
  assert car.drive(DT_MDL * 3, 20., wheel=wheel)
  assert car.dh.turn_latched == car.turn and car.dh.turn_heading_deg < 15.


# ── a corner where the car turned before (equinox_turn_memory.py) ──

def side_of(side):
  return ed.BLINKER_LEFT if side > 0 else ed.BLINKER_RIGHT


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("atc", ["turn", "atc"])
def test_known_corner_starts_the_turn_while_the_navigation_is_far(side, atc):
  car = Car(side, 75., atc=atc)
  assert not car.drive(.5, 20.)
  car.memory = side_of(side)
  assert car.drive(.3, 20.)
  dist = car.dist
  car.memory = 0                       # the place is passed: the turn goes on as any other
  assert car.drive(1., 20., wheel=30.) and car.dist < dist and car.dh.turn_latched == car.turn


@pytest.mark.parametrize("side", SIDES)
def test_known_corner_needs_all_that_a_turn_needs(side):
  """The blinker, the instruction and the memory for the same side, lateral control, below the turn speed."""
  def far(memory=side_of(side), atc="turn", **kw):
    car = Car(side, 75., atc=atc)
    car.memory = memory
    return car.drive(.5, kw.pop("v_kph", 20.), **kw)
  assert far()
  assert not far(blinker=False)
  assert not far(memory=side_of(-side)) and not far(memory=0)
  assert not far(atc="fork") and far(atc="none") == far(atc="none", memory=0)      # (slow with the blinker on, the car turns without a navigation too)
  assert not far(lat=False, engaged=False)
  assert not far(v_kph=60.)


@pytest.mark.parametrize("side", SIDES)
def test_known_corner_does_not_undo_a_cancel(side):
  car = Car(side, 75.)
  car.memory = side_of(side)
  assert car.drive(.5, 20.)
  car.drive(.6, 20., torque=-3.)       # the driver pushes back
  assert car.dh.turn_latched == ed.TURN_NONE
  assert not car.drive(.5, 20.)


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("torque", [0., 1.5, -1.5])
@pytest.mark.parametrize("atc", ["turn", "atc"])
def test_known_corner_leaves_a_lane_change_alone(side, torque, atc):
  """Under way, let go, helped or pushed back: every frame as without the memory."""
  def frames(memory):
    car = changing_lane(side, 75.)
    car.atc, car.memory, out = atc, memory, []
    while car.dist > 2. and (torque >= 0. or len(out) < 40):
      car.drive(DT_MDL, 25., torque=torque)
      out.append((car.dh.lane_change_state, car.dh.turn_latched, car.dh.desire))
      if car.dh.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange) and torque >= 0.:
        break                          # the change is over: from here on the corner counts again
    return out
  a, b = frames(0), frames(side_of(side))
  assert len(b) > 5 and a[:len(b) - 1] == b[:-1]
  assert torque >= 0. or a == b        # pushed back: the change is dropped and no turn comes


@pytest.mark.parametrize("side", SIDES)
def test_known_corner_starts_nothing_against_the_driver(side):
  car = Car(side, 75.)
  car.drive(.5, 20.)
  car.memory = side_of(side)
  assert not car.drive(.5, 20., torque=-1.5)
  assert car.drive(.3, 20.)            # let go: the turn may start


# ── ... and until that place is close the turn waits ──

def wait_of(side):
  return side_of(side) + ed.TURN_MEMORY_WAIT


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("atc, last_lane, dist", [("turn", False, 24.), ("turn", True, 58.), ("atc", True, 58.)])
def test_known_corner_holds_the_navigations_start(side, atc, last_lane, dist):
  free, held = Car(side, dist, atc=atc, last_lane=last_lane), Car(side, dist, atc=atc, last_lane=last_lane)
  assert free.drive(.5, 20.)
  held.memory = wait_of(side)
  assert not held.drive(1., 20.) and held.dh.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
  held.memory = 0 if last_lane or side < 0 else side_of(side)
  assert held.drive(.3, 20.)           # close now, or the memory's thread is gone: as without it


@pytest.mark.parametrize("side", SIDES)
def test_the_wait_holds_only_its_own_side(side):
  car = Car(side, 20.)
  car.memory = wait_of(-side)
  assert car.drive(.5, 20.)


@pytest.mark.parametrize("side", SIDES)
def test_the_wait_leaves_a_turn_under_way_alone(side):
  car = Car(side, 24.)
  assert car.drive(.5, 20.)
  car.memory = wait_of(side)
  for _ in range(10):
    car.drive(DT_MDL, 20.)
    assert car.dh.turn_latched == car.turn


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("v_kph", [20., 6.])
def test_the_drivers_wheel_ends_the_wait(side, v_kph):
  """The driver turns in before the place: the signal does not stay behind, under 10 km/h too."""
  car = Car(side, 15.)
  car.memory = wait_of(side)
  assert not car.drive(.5, v_kph)
  assert car.drive(1., v_kph, wheel=70., torque=1.5)


@pytest.mark.parametrize("side", SIDES)
def test_moving_off_at_the_lights_waits_too(side):
  car = Car(side, 15.)
  car.memory = wait_of(side)
  assert not car.drive(1., 0.) and not car.drive(.5, 5.)
  car.memory = side_of(side)
  assert car.drive(.3, 5.)


# ── a known corner without a navigation turn ──

def alone(side, memory=None, **kw):
  """(the turn came, its Car) at 32 km/h: too fast for a turn from the blinker alone."""
  car = Car(side, 0., atc=kw.pop("atc", "none"))
  car.drive(.5, 32., blinker=False)
  car.memory = side_of(side) + ed.TURN_MEMORY_ALONE if memory is None else memory
  return car.drive(.5, kw.pop("v_kph", 32.), **kw), car


@pytest.mark.parametrize("side", SIDES)
def test_known_corner_starts_the_turn_without_the_navigation(side):
  came, car = alone(side)
  assert came and car.dh.turn_by_driver and car.dh.desire == car.turn
  car.memory = 0                       # past the place: the turn goes on
  assert car.drive(1., 25., wheel=30.) and car.dh.turn_latched == car.turn


@pytest.mark.parametrize("side", SIDES)
def test_without_the_navigation_the_known_corner_needs_all_of_these(side):
  assert not alone(side, memory=0)[0] and not alone(side, memory=side_of(-side) + ed.TURN_MEMORY_ALONE)[0]
  assert not alone(side, memory=side_of(side))[0] and not alone(side, memory=wait_of(side))[0]
  assert not alone(side, blinker=False)[0]
  assert not alone(side, lat=False)[0] and not alone(side, lat=False, engaged=False)[0]
  assert not alone(side, torque=-1.5)[0]
  assert not alone(side, v_kph=60.)[0]


@pytest.mark.parametrize("side", SIDES)
def test_without_the_navigation_a_push_back_or_the_blinker_off_ends_the_turn(side):
  for kw in ({"torque": -3.}, {"blinker": False}):
    came, car = alone(side)
    assert came
    car.drive(.8, 25., **kw)
    assert car.dh.turn_latched == ed.TURN_NONE
    assert not car.drive(.5, 32., **{k: v for k, v in kw.items() if k == "blinker"})


@pytest.mark.parametrize("side", SIDES)
def test_without_the_navigation_a_lane_change_under_way_goes_on(side):
  car = changing_lane(side, 0.)
  car.atc, car.memory = "none", side_of(side) + ed.TURN_MEMORY_ALONE
  car.drive(DT_MDL * 5, 32.)
  assert car.dh.lane_change_state == LaneChangeState.laneChangeStarting and car.dh.turn_latched == ed.TURN_NONE


def test_the_wait_is_what_the_memory_sends():
  from openpilot.frogpilot.selfdrive.controls.lib import equinox_turn_memory as tm
  assert (wait_of(1.), wait_of(-1.)) == (tm.WAIT[tm.LEFT], tm.WAIT[tm.RIGHT]) and (side_of(1.), side_of(-1.)) == (tm.START[tm.LEFT], tm.START[tm.RIGHT])
  for side in (1., -1.):
    assert side_of(side) + ed.TURN_MEMORY_ALONE == tm.ALONE[tm.LEFT if side > 0 else tm.RIGHT]


TestEquinoxTurnStart = pytest.collect(globals())
