"""Equinox custom: a right fork on a slow road is taken slower than the road limit (equinox_auto_turn_control.py)."""
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_turn_control as atc

FORK_LEFT, FORK_RIGHT, TOLLGATE = 7, 6, 153   # nTBTTurnType


def fork(turn_type, road_limit, dist, next_dist=0):
  c = atc.AutoTurnControl()
  c.set_params(2, 15, 3, 25)
  c.nRoadLimitSpeed = road_limit
  packet = {"nRoadLimitSpeed": road_limit, "nTBTTurnType": turn_type, "nTBTDist": dist}
  if next_dist:
    packet.update(nTBTTurnType=FORK_LEFT, nTBTTurnTypeNext=turn_type, nTBTDistNext=next_dist)
  c.update_tbt(packet, 0.)
  return c, c.update(0., 60. / 3.6, 0., False, 0., 0.)


@pytest.mark.parametrize("road_limit, target", [(30, 30), (40, 40), (50, atc.RIGHT_FORK_MAX_KPH), (60, 60), (80, 80)])
def test_right_fork_target(road_limit, target):
  c, cap = fork(FORK_RIGHT, road_limit, 10)
  assert cap == target and c.speed_target()[0] == target


@pytest.mark.parametrize("turn_type", [FORK_LEFT, TOLLGATE])
def test_others_keep_the_road_limit(turn_type):
  assert fork(turn_type, 50, 10)[1] == 50


def test_one_step_is_at_most_15_percent():
  assert atc.RIGHT_FORK_MAX_KPH >= 0.85 * atc.RIGHT_FORK_SLOW_ROAD_KPH


def test_slowdown_starts_about_100_m_earlier():
  # 80 km/h: where the cap comes down to the car's speed
  def start(turn_type):
    return next(d for d in range(1000, 0, -1) if fork(turn_type, 50, d)[1] <= 80.)
  assert 80 < start(FORK_RIGHT) - start(FORK_LEFT) < 130


def test_a_right_fork_after_another_instruction_counts_too():
  c, cap = fork(FORK_RIGHT, 50, 10, next_dist=5)
  assert cap == atc.RIGHT_FORK_MAX_KPH and c.target_turn_info() == 4


TestEquinoxForkSpeed = pytest.collect(globals())
