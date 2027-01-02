"""Equinox custom: the 15 km/h cap past a navigation turn ends when the car is through the corner (equinox_auto_turn_control.py)."""
import math

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_turn_control as atc

DT = 0.05
V = 18. / 3.6
LEFT, RIGHT = 12, 13   # nTBTTurnType


def wheel_for(radius_m):
  return math.degrees(math.atan(atc.TURN_OUT_WHEELBASE / radius_m)) * atc.TURN_OUT_STEER_RATIO


class Drive:
  def __init__(self, turn_type):
    self.c = atc.AutoTurnControl()
    self.c.set_params(3, 15, 3, 0)
    self.t = 0.
    self.packet(turn_type, 25)

  def packet(self, turn_type, dist):
    self.c.update_tbt({"nRoadLimitSpeed": 30, "nTBTTurnType": turn_type, "nTBTDist": dist}, self.t)

  def go(self, metres, wheel, v=V):
    cap = atc.NO_LIMIT_KPH
    for _ in range(round(metres / (v * DT))):
      self.t += DT
      self.c.last_packet_t = self.t
      cap = self.c.update(self.t, v, v * DT, False, 0., wheel)
    return cap


@pytest.mark.parametrize("turn_type, side", [(LEFT, 1.), (RIGHT, -1.)])
def test_released_once_through_the_corner(turn_type, side):
  d = Drive(turn_type)
  d.go(20., 0.)
  assert d.go(12., side * wheel_for(10.)) <= 15.     # past the point, mid corner
  assert d.c.turn_hold_m > 5.
  assert d.go(1., side * 10.) == atc.NO_LIMIT_KPH    # 69 deg turned, wheel back
  assert d.c.turn_hold_m == 0.


def test_kept_while_the_wheel_is_still_turned():
  d = Drive(RIGHT)
  d.go(20., 0.)
  assert d.go(14., -wheel_for(10.)) <= 15.
  assert d.go(1., -40.) <= 15.


@pytest.mark.parametrize("wheel", [0., 100.])
def test_kept_when_not_turned_or_turned_the_other_way(wheel):
  d = Drive(RIGHT)
  d.go(20., 0.)
  assert d.go(12., wheel) <= 15.
  assert d.go(16., 0.) == atc.NO_LIMIT_KPH           # the distance still ends it


def test_unknown_wheel_angle_ends_by_distance():
  d = Drive(RIGHT)
  d.go(26., None)
  assert d.go(15., None) <= 15.
  assert d.go(8., None) == atc.NO_LIMIT_KPH


def test_the_next_turn_starts_from_zero():
  d = Drive(RIGHT)
  d.go(20., 0.)
  d.go(12., -wheel_for(10.))
  d.go(1., 0.)
  assert d.c.turn_hold_m == 0.
  d.packet(LEFT, 28)
  d.go(1., 0.)
  assert d.c.turn_armed == 1 and abs(d.c.turn_armed_heading) < 1.
  assert d.go(30., 0.) <= 15.                        # straight past it: held, the last turn does not count


@pytest.mark.parametrize("turn_type, side, info", [(LEFT, 1., 1), (RIGHT, -1., 2)])
def test_distance_flicker_at_the_point_is_the_same_turn(turn_type, side, info):
  d = Drive(turn_type)
  d.go(20., 0.)
  d.go(9., side * wheel_for(10.))                    # past the point, about 50 deg turned
  d.c.xTurnInfo, d.c.xDistToTurn = info, 1.          # and the point is ahead again
  d.go(4.25, side * wheel_for(10.))
  d.packet(turn_type, 150)                           # the next instruction
  assert d.go(1., side * 10.) > 15.                  # through the corner: no second hold
  assert d.c.turn_hold_m == 0.


def test_a_second_turn_the_same_way_starts_from_zero():
  d = Drive(RIGHT)
  d.go(20., 0.)
  d.go(12., -wheel_for(10.))
  d.go(1., 0.)
  d.packet(RIGHT, 28)
  d.go(1., 0.)
  assert d.c.turn_armed == 2 and abs(d.c.turn_armed_heading) < 1.


TestEquinoxTurnHold = pytest.collect(globals())
