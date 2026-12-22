"""Equinox custom: the AI step of the HUD's TR tile (equinox_ai_gap.py) inside the following gap."""
import math
import random

import pytest

from cereal import log

from openpilot.frogpilot.controls.lib import equinox_ai_gap as ai
from openpilot.frogpilot.controls.lib import equinox_follow_gap as gap
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

DT = 0.05
P = log.LongitudinalPersonality


def new():
  return gap.EquinoxFollowGap(log=False)


def step(follow, kph=60., dist=30., vrel=0., gas=False, brake=False, mode=3, selected=True, traffic=False,
         personality=P.standard, long_active=True, lat=0., lane_change=False, a_target=0., for_lead=True):
  v = kph / 3.6
  return follow.update(DT, v, personality, dist is not None, dist or 0., v + vrel, 0., long_active, gas, brake, 0., lat,
                       lane_change, traffic, mode, selected, a_target, for_lead)


def warm(follow, frames=600, **kwargs):
  for _ in range(frames):
    step(follow, **kwargs)


def press_brake(follow, dist=25., vrel=-0.5, **kwargs):
  """Closing on the lead, then the driver brakes; longActive drops on the very frame of the press."""
  warm(follow, frames=60, dist=dist, vrel=vrel, **kwargs)
  step(follow, dist=dist - .1, vrel=vrel, brake=True, long_active=False, **kwargs)


def test_stop_gap_is_the_mpc_one():
  assert ai.STOP_GAP_M == STOP_DISTANCE


@pytest.mark.parametrize("kph", [20., 30., 45., 70., 100., 140.])
def test_starts_at_the_standard_gap(kph):
  follow = new()
  want = gap.band(kph / 3.6)[1]
  warm(follow, kph=kph, dist=6. + want * kph / 3.6)
  assert follow.ai.target == pytest.approx(want, abs=0.01)
  assert follow.tr == pytest.approx(want, abs=0.06)


@pytest.mark.parametrize("kind, learned, kwargs", [
  ("strong", ai.BRAKE_STRONG_STEP_S, {"a_target": -0.45}),
  ("strong", ai.BRAKE_STRONG_STEP_S, {"a_target": -0.45, "dist": 45.}),
  ("close", ai.BRAKE_CLOSE_STEP_S, {"a_target": -0.35}),
  ("other", 0., {"a_target": -0.35, "dist": 45.}),               # weak request, far away
  ("other", 0., {"a_target": -0.35, "vrel": 0.}),                # weak request, not closing
])
def test_why_the_driver_braked(kind, learned, kwargs):
  follow = new()
  warm(follow)
  press_brake(follow, **kwargs)
  assert follow.ai.learned == pytest.approx(learned, abs=1e-3)
  assert follow.ai.brakes == {"strong": 0, "close": 0, "other": 0} | {kind: 1}


def test_brake_learns_once_per_cooldown():
  follow = new()
  warm(follow)
  press_brake(follow)
  press_brake(follow)
  assert follow.ai.brakes["close"] == 1


def test_an_old_request_is_forgotten():
  follow = new()
  warm(follow)
  warm(follow, frames=20, dist=25., a_target=-1.)
  warm(follow, frames=60, dist=25.)
  step(follow, dist=25., brake=True)
  assert follow.ai.brakes["strong"] == 0


def test_signal_widens_at_once_and_lets_go_slowly():
  follow = new()
  warm(follow, dist=25.)
  tr = follow.tr
  warm(follow, frames=80, dist=25., vrel=-1., a_target=-0.7)
  assert follow.ai.signal == pytest.approx(ai.SIGNAL_MAX_S, abs=0.01)
  assert follow.tr == pytest.approx(gap.band(60 / 3.6)[1] + ai.SIGNAL_MAX_S, abs=0.02)   # though the lead is closing in
  assert follow.tr > tr + 0.2
  warm(follow, frames=200, dist=30.)
  assert 0.15 < follow.ai.signal < ai.SIGNAL_MAX_S
  warm(follow, frames=2400, dist=30.)
  assert follow.ai.signal < 0.01
  assert follow.ai.target == pytest.approx(gap.band(60 / 3.6)[1], abs=0.02)


@pytest.mark.parametrize("kwargs", [{"for_lead": False}, {"vrel": 0.}, {"kph": 28.}, {"long_active": False}, {"a_target": None},
                                    {"a_target": -0.1}, {"dist": None}])
def test_no_signal(kwargs):
  follow = new()
  warm(follow, **{"vrel": -1., "a_target": -1.} | kwargs)
  assert follow.ai.signal == 0.


def test_no_signal_in_a_jam():
  follow = new()
  warm(follow, frames=1300, kph=15., dist=12.)
  warm(follow, frames=100, kph=35., dist=12., vrel=-1., a_target=-1.)
  assert follow.learner.jam.jam and follow.ai.signal == 0.


def test_brake_without_the_plan_is_not_learned():
  follow = new()
  warm(follow)
  press_brake(follow, a_target=None)
  assert follow.ai.learned == 0. and sum(follow.ai.brakes.values()) == 0


def test_gas_closes_up_and_standard_keeps_its_own_scale():
  follow = new()
  warm(follow, dist=35.)
  step(follow, dist=35., gas=True)
  assert follow.ai.learned == pytest.approx(-ai.GAS_STEP_S, abs=1e-3)
  assert follow.gap_scale == 1.


@pytest.mark.parametrize("kwargs", [{"lat": 2.}, {"lane_change": True}, {"kph": 28.}])
def test_not_learned(kwargs):
  follow = new()
  warm(follow, **kwargs)
  press_brake(follow, **kwargs)
  assert follow.ai.learned == 0.


def test_not_learned_in_a_jam():
  follow = new()
  warm(follow, frames=1300, kph=15., dist=12.)
  assert follow.learner.jam.jam
  step(follow, kph=15., dist=12., gas=True)
  assert follow.ai.learned == 0.


def test_every_drive_starts_over():
  follow = new()
  warm(follow)
  press_brake(follow, a_target=-1.)
  assert follow.ai.learned > 0. and follow.ai.signal > 0.
  assert new().ai.learned == new().ai.signal == 0.


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
def test_log_only_changes_nothing(personality):
  today, logged = new(), new()
  rng = random.Random(1)
  for i in range(4000):
    kwargs = {"kph": 20 + 60 * abs(math.sin(i / 900)), "dist": 30 + 12 * math.sin(i / 90), "vrel": math.cos(i / 90),
              "a_target": math.sin(i / 90), "gas": rng.random() < .01, "brake": rng.random() < .01, "personality": personality}
    assert step(today, mode=0, selected=False, **kwargs) == step(logged, mode=1, selected=True, **kwargs)
  assert logged.ai.target is not None and today.ai.target is None


def test_signal_mode_ignores_what_it_learned():
  follow = new()
  follow.ai.learned = -0.25
  warm(follow, mode=2)
  assert follow.ai.target == pytest.approx(gap.band(60 / 3.6)[1], abs=0.01)
  warm(follow, mode=2, vrel=-1., a_target=-1.)
  assert follow.ai.target == pytest.approx(gap.band(60 / 3.6)[1] + ai.SIGNAL_MAX_S, abs=0.01)


def test_limits_and_rates():
  follow = new()
  rng = random.Random(3)
  kph = 50.
  for i in range(15000):
    kph = min(max(kph + rng.uniform(-.3, .3), 0.), 140.)
    dist = None if i % 1500 < 60 else 30 + 25 * math.sin(i / 70)
    before = follow.ai.target
    tr = step(follow, kph=kph, dist=dist, vrel=8 * math.sin(i / 200), a_target=-3.5 * math.sin(i / 50), gas=rng.random() < .02, brake=rng.random() < .02)
    floor = gap.floor_tr(kph / 3.6)
    assert floor - 1e-9 <= tr <= ai.TR_CAP_S + 1e-9
    assert abs(follow.ai.learned) <= ai.LEARN_MAX_S
    assert 0. <= follow.ai.signal <= ai.SIGNAL_MAX_S
    if before is not None:
      assert follow.ai.target - before <= ai.RISE_PER_S * DT + 1e-9 or follow.ai.target == floor
      assert follow.ai.target - before >= -ai.FALL_PER_S * DT - 1e-9


def test_switching_never_jumps():
  follow = new()
  warm(follow, dist=60.)
  tr = follow.tr
  for selected, traffic, personality in ((False, False, P.relaxed), (True, False, P.relaxed), (False, True, P.relaxed),
                                         (True, False, P.aggressive), (False, False, P.aggressive)):
    for _ in range(200):
      now = step(follow, dist=60., selected=selected, traffic=traffic, personality=personality)
      assert -gap.TR_FALL_PER_S * DT - 1e-9 <= now - tr <= gap.TR_RISE_PER_S * DT + 1e-9
      tr = now


def test_learned_part_waits_while_another_profile_is_on():
  follow = new()
  warm(follow)
  follow.ai.learned = 0.1
  warm(follow, selected=False)
  assert follow.ai.learned == 0.1


@pytest.mark.parametrize("learned, a_target", [(float("nan"), 0.), (0., float("nan"))])
def test_a_fault_falls_back_to_standard(learned, a_target):
  follow = new()
  warm(follow)
  follow.ai.learned = learned
  step(follow, a_target=a_target)
  assert follow.ai is None
  warm(follow)
  low, _, high = gap.band(60 / 3.6, 1., gap.STANDARD)
  assert low <= follow.tr <= high
