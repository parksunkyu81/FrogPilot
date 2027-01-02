from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib.equinox_steer_cutoff import EquinoxSteerCutoff

KPH = 1. / 3.6
MIN = 10. * KPH


def off_speed(decel):
  cutoff, v = EquinoxSteerCutoff(MIN), 20. * KPH
  while not cutoff.update(v, -decel):
    v -= decel * 0.01
  return v


@pytest.mark.parametrize("decel", [0.5, 1.6, 3., 5.])
def test_release_arrives_above_the_limit(decel):
  assert off_speed(decel) - decel * 0.05 > MIN
  assert off_speed(decel) < MIN + 2.01 * KPH


def test_steady_speed_is_unchanged():
  cutoff = EquinoxSteerCutoff(MIN)
  assert not cutoff.update(10.1 * KPH, 0.)
  assert cutoff.update(10. * KPH, 0.)
  assert not cutoff.update(10.1 * KPH, 0.5)


def test_does_not_flap_while_slowing():
  cutoff = EquinoxSteerCutoff(MIN)
  assert cutoff.update(10.5 * KPH, -1.6)
  assert cutoff.update(10.4 * KPH, -0.1)       # brake eased, still slowing
  assert not cutoff.update(10.4 * KPH, 0.2)    # pulling away again


TestEquinoxSteerCutoff = pytest.collect(globals())
