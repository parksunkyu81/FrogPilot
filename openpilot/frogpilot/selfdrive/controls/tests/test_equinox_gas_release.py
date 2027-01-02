from types import SimpleNamespace

from openpilot.frogpilot.car.tunes import equinox_gm_tune as cc
from openpilot.frogpilot.common.tests import equinox_cases as pytest

DT = 0.04


def car(lead=0., v_rel=0., eb=0., depth=0., pitch=0.):
  return SimpleNamespace(equinox_rise_scale=1.15, equinox_lead_distance=lead, equinox_lead_v_rel=v_rel, equinox_pedal_last=0., equinox_gas_release_t=0.,
                         equinox_post_brake=False, equinox_post_brake_t=0., equinox_restart_t=0., equinox_restart=False, equinox_restart_done=False,
                         equinox_eb_strength=eb, equinox_eb_depth=depth, equinox_eb_ceiling=None, equinox_eb_release_t=None, equinox_eb_holding=False,
                         equinox_eb_holding_t=0., equinox_pitch=SimpleNamespace(x=pitch))


def run(c, request, seconds=DT, kph=50., gas=False, paused=False, long_active=None, accel=0.3):
  long_active = not gas if long_active is None else long_active
  return [cc.EquinoxPedalController.equinox_pedal_limit(c, request if long_active and not paused else 0., paused, kph / 3.6, accel, long_active, 0., gas)
          for _ in range(round(seconds / DT))]


def hold(kph, pitch=0.):
  return cc.equinox_engine_brake_ceiling(kph / 3.6, pitch, 0., 0.)


def press_and_release(c, request, seconds=1., kph=50., wait=0.12, **kw):
  """The foot is off for a moment before openpilot drives the pedal again."""
  run(c, 0., 1., kph, gas=True)
  run(c, 0., wait, kph, long_active=False)
  return run(c, request, seconds, kph, **kw)


@pytest.mark.parametrize("kph", [15., 30., 50., 80., 110.])
@pytest.mark.parametrize("lead", [0., 15.])
def test_starts_at_the_hold_pedal(kph, lead):
  pedal = press_and_release(car(lead=lead), 0.4, kph=kph)
  rise = 0.35 * 1.15 * DT
  assert hold(kph) < pedal[0] <= hold(kph) + rise + 1e-9
  assert max(b - a for a, b in zip(pedal, pedal[1:], strict=False)) <= rise + 1e-9


@pytest.mark.parametrize("request_", [0., 0.02, 0.06, 0.1, 0.13])
def test_never_more_than_asked_for(request_):
  assert max(press_and_release(car(), request_)) <= request_ + 1e-9


def test_grade():
  up, level, down = (press_and_release(car(pitch=p), 0.4)[0] for p in (0.03, 0., -0.03))
  assert up > level > down >= hold(50.) / 2


def test_engine_braking_keeps_its_ceiling():
  ceiling = cc.equinox_engine_brake_ceiling(50. / 3.6, 0., 1., 0.4)
  assert max(press_and_release(car(eb=1., depth=0.4), 0.4)) <= ceiling + 1e-9 < hold(50.)


def without_gas(c, request=0.4, **kw):
  run(c, 0., 1., long_active=False)
  return run(c, request, 1., **kw)


def test_only_after_a_gas_press():
  first = without_gas(car())[0]
  assert first <= cc.EQUINOX_PEDAL_DEAD_ZONE + 0.35 * 1.15 * DT + 1e-9
  late = car()
  run(late, 0., 1., gas=True)
  run(late, 0., cc.EQUINOX_GAS_RELEASE_S + DT, long_active=False)
  assert run(late, 0.4)[0] == pytest.approx(first)


def test_a_brake_or_main_after_the_gas_ends_it():
  c, braked = car(), car()
  run(c, 0., 1., gas=True)
  for x in (c, braked):
    assert run(x, 0.4, 0.2, paused=True) == [0.] * 5
  assert run(c, 0.4, 2.) == run(braked, 0.4, 2.)


def test_a_plan_that_slows_down_starts_as_before():
  assert press_and_release(car(), 0.09, accel=-0.1) == without_gas(car(), request=0.09, accel=-0.1)


def test_slow_as_before():
  assert press_and_release(car(), 0.3, kph=11.)[0] <= 0.35 * 1.15 * DT + 1e-9


def test_no_pedal_while_the_foot_is_on():
  assert run(car(), 0., 1., gas=True) == [0.] * 25


TestEquinoxGasRelease = pytest.collect(globals())
