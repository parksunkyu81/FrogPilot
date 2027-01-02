"""Equinox custom: the lowest road limit on the way to a fork stays its target (FORK_HOLD_M in equinox_auto_turn_control.py)."""
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_turn_control as atc

FORK_LEFT, FORK_LEFT_2, FORK_RIGHT, TOLLGATE = 7, 44, 6, 153   # nTBTTurnType


class Drive:
  def __init__(self):
    self.c = atc.AutoTurnControl()
    self.c.set_params(2, 15, 0, 25)
    self.t = 0.

  def step(self, turn_type, limit, dist, packets=8):
    """The phone repeats a packet until the new limit counts (more than 5)."""
    for _ in range(packets):
      self.t += 0.1
      self.c.update_tbt({"nRoadLimitSpeed": limit, "nTBTTurnType": turn_type, "nTBTDist": dist}, self.t)
      cap = self.c.update(self.t, 30. / 3.6, 0., False, 0., 0.)
    return cap


@pytest.mark.parametrize("turn_type", [FORK_LEFT, FORK_RIGHT])
def test_cap_keeps_coming_down_when_the_limit_rises(turn_type):
  # 00000064 2526 s: 30 -> 50 km/h 76 m before the fork, the cap went from 36 to 53
  d = Drive()
  caps = [d.step(turn_type, limit, dist) for limit, dist in [(30, 95), (30, 78), (50, 73), (50, 44), (50, 10)]]
  assert caps == sorted(caps, reverse=True)
  assert caps[0] < 38. and caps[-1] == 30.
  assert d.c.speed_target()[0] == 30.


def test_a_lower_limit_still_counts():
  d = Drive()
  d.step(FORK_LEFT, 50, 150)
  assert d.step(FORK_LEFT, 30, 10) == 30.


def test_a_limit_from_before_the_approach_is_not_held():
  d = Drive()
  d.step(FORK_LEFT, 30, 300)
  assert d.step(FORK_LEFT, 50, 190, packets=1) < 60.   # the old limit until enough packets came
  d = Drive()
  d.step(FORK_LEFT, 30, 300)
  d.step(FORK_LEFT, 50, 250)
  assert d.step(FORK_LEFT, 50, 10) == 50.


def test_another_fork_starts_over():
  for turn_type, dist in [(FORK_LEFT_2, 60), (FORK_LEFT, 150)]:   # another instruction, or the same type further away
    d = Drive()
    d.step(FORK_LEFT, 30, 70)
    d.c.nRoadLimitSpeed = 50
    d.step(turn_type, 50, dist)
    assert d.step(turn_type, 50, 10) == 50.


def test_a_small_step_back_in_the_distance_is_the_same_fork():
  d = Drive()
  d.step(FORK_LEFT, 30, 81)
  d.step(FORK_LEFT, 50, 97)
  assert d.step(FORK_LEFT, 50, 10) == 30.


def test_passing_the_fork_clears_it():
  d = Drive()
  d.step(FORK_LEFT, 30, 5)
  d.c.update(d.t, 30. / 3.6, 6., False, 0., 0.)
  assert d.c.fork_hold_kph == atc.NO_LIMIT_KPH


def test_a_faster_road_keeps_its_limit():
  d = Drive()
  d.step(FORK_LEFT, 50, 150)
  assert d.step(FORK_LEFT, 80, 10) == 80.


def test_no_known_limit_is_not_held():
  d = Drive()
  d.step(FORK_LEFT, 0, 150)
  assert d.c.nRoadLimitSpeed == 30
  assert d.step(FORK_LEFT, 50, 10) == 50.


def test_a_tollgate_keeps_the_road_limit():
  d = Drive()
  d.step(TOLLGATE, 30, 150)
  assert d.step(TOLLGATE, 50, 10) == 50.


TestEquinoxForkHold = pytest.collect(globals())
