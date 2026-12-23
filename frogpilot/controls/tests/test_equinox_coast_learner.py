"""Equinox custom: the coast deceleration learner and the turn slope made from it (equinox_coast_learner.py)."""
import json
import math

import pytest

from openpilot.frogpilot.controls.lib import equinox_auto_turn_control as atc
from openpilot.frogpilot.controls.lib import equinox_coast_learner as cl

DT = 0.05
COAST = 0.46   # what the car does on the level


def coast(learner, kph, pitch, seconds=30., **kwargs):
  a_ego = -COAST - 9.81 * math.sin(pitch) if math.isfinite(pitch) else -COAST
  args = {"pedal_cmd": 0., "gas": False, "brake": False, "long_active": True, "lat_accel": 0., "pitch": pitch} | kwargs
  for i in range(int(seconds / DT)):
    learner.update(i * DT, DT, kph / 3.6, a_ego, **args)


@pytest.mark.parametrize("pitch", [-0.04, -0.02, 0., 0.03])
def test_grade_does_not_change_what_is_learned(pitch):
  learner = cl.EquinoxCoastLearner(log=False)
  coast(learner, 50., pitch)
  assert learner.coast_decel(50. / 3.6) == pytest.approx(COAST, abs=1e-6)


def test_nothing_learned_without_coasting():
  learner = cl.EquinoxCoastLearner(log=False)
  for off in ({"pedal_cmd": 0.1}, {"gas": True}, {"brake": True}, {"long_active": False}, {"lat_accel": 1.5}):
    coast(learner, 50., 0., 5., **off)
  coast(learner, 50., math.nan, 5.)
  assert all(n == 0 for _, n in learner.coast)


def test_state_round_trip():
  learner = cl.EquinoxCoastLearner(log=False)
  coast(learner, 50., -0.02)
  assert cl.EquinoxCoastLearner(learner.to_json(), log=False).coast_decel(50. / 3.6) == pytest.approx(COAST, abs=1e-3)


def test_old_state_with_the_grade_in_it_is_dropped():
  # the comma 3's own state on 2026-12-23
  old = json.dumps({"v": 1, "coast": [[0.175, 1362], [0.264, 9070], [0.297, 8819], [0.362, 8130], [0.161, 10492], [0.156, 8909],
                                      [0.178, 8069], [0.357, 5042], [0.286, 3453], [0.261, 869], [0.05, 0], [0.05, 0], [0.05, 0]]})
  assert all(n == 0 for _, n in cl.EquinoxCoastLearner(old, log=False).coast)
  assert atc.auto_decel_rate(old) == atc.AUTO_DECEL_FALLBACK


def test_turn_slope_stays_near_the_fallback():
  learner = cl.EquinoxCoastLearner(log=False)
  for kph in (30., 40., 50., 60.):
    coast(learner, kph, -0.03)
  assert atc.auto_decel_rate(learner.to_json()) == pytest.approx(0.25, abs=0.01)
