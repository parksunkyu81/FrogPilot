"""Equinox custom: the Acceleration Profile's ceilings on the comma-pedal Equinox."""
import pytest

from openpilot.frogpilot.controls.lib import equinox_pedal_level as lvl

DT = 0.05
ECO, STANDARD, SPORT, SPORT_PLUS = 1, 0, 2, 3  # AccelerationProfile values
ORDER = (ECO, STANDARD, SPORT, SPORT_PLUS)


def ceiling(profile, kph):
  return lvl.EquinoxPedalLevel(log=False).update_profile(DT, profile, kph / 3.6, True)


def test_ceilings_match_the_table():
  for profile in ORDER:
    for v, want in zip(lvl.SPEED_BP, lvl.CEILINGS[lvl.profile_level(profile)], strict=True):
      assert ceiling(profile, v * 3.6) == pytest.approx(want)


def test_profiles_are_ordered_in_even_steps():
  for kph in range(0, 131):
    c = [ceiling(p, kph) for p in ORDER]
    for lower, higher in zip(c[:-1], c[1:], strict=True):
      assert 1.10 < higher / lower < 1.45


def test_ceilings_fall_with_speed():
  for profile in ORDER:
    c = [ceiling(profile, kph) for kph in range(0, 160)]
    assert all(a >= b for a, b in zip(c[:-1], c[1:], strict=True))


def test_profile_change_ramps():
  level = lvl.EquinoxPedalLevel(log=False)
  last = level.update_profile(DT, ECO, 40 / 3.6, True)
  step = lvl.GAIN_SLEW_PER_S * DT * lvl.mid_ceiling(40 / 3.6)
  for _ in range(200):
    new = level.update_profile(DT, SPORT_PLUS, 40 / 3.6, True)
    assert 0. <= new - last <= step + 1e-9
    last = new
  assert last == pytest.approx(ceiling(SPORT_PLUS, 40))
