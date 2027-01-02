from types import SimpleNamespace

from openpilot.frogpilot.car.tunes import equinox_gm_tune as cc
from openpilot.frogpilot.common.tests import equinox_cases as pytest

DT = 0.04
START = cc.EQUINOX_PEDAL_DEAD_ZONE
RISE = 0.35 * 1.15 * DT   # the fastest rise at MID


def car(**kw):
  c = SimpleNamespace(equinox_rise_scale=1.15, equinox_lead_distance=0., equinox_lead_v_rel=0., equinox_pedal_last=0., equinox_gas_release_t=0.,
                      equinox_post_brake=False, equinox_post_brake_t=0., equinox_restart_t=0., equinox_restart=False, equinox_restart_done=False,
                      equinox_eb_strength=0., equinox_eb_depth=0., equinox_eb_ceiling=None, equinox_eb_release_t=None, equinox_eb_holding=False,
                      equinox_eb_holding_t=0., equinox_pitch=SimpleNamespace(x=0.))
  c.__dict__.update(kw)
  return c


def run(c, request, seconds=DT, kph=50., accel=0.3, paused=False, long_active=True):
  return [cc.EquinoxPedalController.equinox_pedal_limit(c, 0. if paused else request, paused, kph / 3.6, accel, long_active, 0.) for _ in range(round(seconds / DT))]


def test_starts_at_the_end_of_the_dead_zone_and_rises_as_before():
  pedal = run(car(), 0.3, 1.)
  assert START < pedal[0] <= START + RISE + 1e-9
  assert max(b - a for a, b in zip(pedal, pedal[1:], strict=False)) <= RISE + 1e-9
  above = run(car(equinox_pedal_last=0.1), 0.3)[0]
  assert 0.1 < above <= 0.1 + RISE + 1e-9                  # no step once the engine already sees the pedal


def test_never_more_than_asked_for():
  for request in (0., 0.01, 0.03, START, 0.055):
    assert max(run(car(), request, 1.)) <= request + 1e-9


def test_the_wait_after_the_brake_stays():
  c = car(equinox_pedal_last=0.1)
  assert run(c, 0.3, 1., paused=True)[-1] == 0.
  pedal = run(c, 0.3, 2.)
  n = round(cc.EQUINOX_POST_BRAKE_HOLD_S / DT)
  assert all(p == 0. for p in pedal[:n - 1])
  first = next(p for p in pedal if p > 0.)
  assert START <= first <= START + RISE


def test_not_at_low_speed_off_or_while_braking():
  slow = run(car(), 0.3, kph=11.)[0]
  assert 0. < slow <= RISE + 1e-9
  assert run(car(), 0.3, paused=True) == [0.]
  c = car()
  run(c, 0.3, long_active=False)
  assert c.equinox_pedal_last <= RISE + 1e-9


def test_coming_down_is_unchanged():
  pedal = run(car(equinox_pedal_last=0.2), 0.02, 1.)
  assert all(b <= a + 1e-9 for a, b in zip(pedal, pedal[1:], strict=False)) and abs(pedal[-1] - 0.02) < 1e-9


def test_engine_braking_still_holds_the_pedal_down():
  c = car(equinox_eb_strength=1., equinox_eb_depth=0.35)
  hold = cc.equinox_engine_brake_ceiling(50. / 3.6, 0., 1., 0.35)
  assert max(run(c, 0.3, 3.)) <= max(hold, START) + 1e-9


TestEquinoxPedalDeadZone = pytest.collect(globals())
