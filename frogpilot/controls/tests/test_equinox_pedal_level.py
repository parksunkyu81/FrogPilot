"""Equinox custom: the comma-pedal level (LOW / MID / HIGH / AUTO) and the hidden Acceleration Profile tables."""
import pytest

from openpilot.frogpilot.controls.lib import equinox_pedal_level as lvl

DT = 0.05
LOW, MID, HIGH, AUTO = range(4)  # EquinoxPedalLevel values
ECO, STANDARD, SPORT, SPORT_PLUS = 1, 0, 2, 3  # AccelerationProfile values


def step(level, param, kph, highway=False, gas=False, accel=0., long_active=True):
  return level.update(DT, param, kph / 3.6, gas, False, long_active, long_active, accel, False, 0., 0., False, highway=highway)


def run(level, param, kph, seconds, highway=False):
  for _ in range(round(seconds / DT)):
    step(level, param, kph, highway)


@pytest.mark.parametrize("param, want, rise", [
  (LOW, [1.15, 0.98, 0.73, 0.61, 0.50, 0.38, 0.32], 0.90),
  (MID, [1.32, 1.14, 0.85, 0.72, 0.65, 0.50, 0.42], 1.15),
  (HIGH, [1.55, 1.36, 1.30, 1.05, 0.85, 0.69, 0.55], 1.40),
])
def test_levels_are_the_0814_ones(param, want, rise):
  for kph, ceiling in zip((0, 20, 30, 60, 80, 100, 130), want, strict=True):
    level = lvl.EquinoxPedalLevel(log=False)
    assert step(level, param, kph) == pytest.approx(ceiling, abs=0.006)
    assert level.rise_scale == rise


def test_auto_is_high_on_the_motorway_and_mid_elsewhere():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 90, 5)
  assert level.is_auto and level.level == "mid"
  run(level, AUTO, 90, lvl.ZONE_HOLD_S - 1, highway=True)
  assert level.level == "mid"  # not yet held long enough
  run(level, AUTO, 90, 2, highway=True)
  assert level.level == "high"
  run(level, AUTO, 90, 10, highway=True)  # the gain slews there
  assert level.max_accel == pytest.approx(lvl.mid_ceiling(25.) * lvl.level_gain("high", 25.))
  assert level.rise_scale == 1.40
  run(level, AUTO, 90, lvl.ZONE_HOLD_S + 1, highway=False)
  assert level.level == "mid"


def test_auto_needs_the_motorway_flag_and_60_kph():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 59, 30, highway=True)
  assert level.level == "mid"
  run(level, AUTO, 75, 30, highway=False)
  assert level.level == "mid"


def test_a_picked_level_stays_on_the_motorway():
  for param, name in ((LOW, "low"), (MID, "mid"), (HIGH, "high")):
    level = lvl.EquinoxPedalLevel(log=False)
    run(level, param, 100, 30, highway=True)
    assert level.level == name and not level.is_auto


def test_auto_steps_up_on_gas_presses():
  level = lvl.EquinoxPedalLevel(log=False)
  for _ in range(20):
    for i in range(round(8 / DT)):
      step(level, AUTO, 45, gas=i * DT > 6, accel=0.6)
  assert level.level == "high"


def test_hidden_profiles_keep_their_tables():
  for profile in (ECO, STANDARD, SPORT, SPORT_PLUS):
    for v, want in zip(lvl.SPEED_BP, lvl.PROFILE_CEILINGS[lvl.profile_level(profile)], strict=True):
      assert lvl.EquinoxPedalLevel(log=False).update_profile(DT, profile, v, True) == pytest.approx(want)
