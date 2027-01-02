from types import SimpleNamespace

from openpilot.frogpilot.car.tunes import equinox_gm_tune as cc
from openpilot.frogpilot.common.tests import equinox_cases as pytest

DT = 0.04
LAUNCH = 0.18
CAP = cc.EQUINOX_RESTART_PEDAL_MAX


def car(v_rel=1.5, distance=6.):
  return SimpleNamespace(equinox_rise_scale=1.15, equinox_lead_distance=distance, equinox_lead_v_rel=v_rel, equinox_pedal_last=0.,
                         equinox_post_brake=False, equinox_post_brake_t=0., equinox_restart_t=0., equinox_restart=False,
                         equinox_restart_done=False,
                         equinox_eb_strength=0., equinox_eb_depth=0., equinox_eb_ceiling=None, equinox_eb_release_t=None, equinox_eb_holding=False, equinox_eb_holding_t=0., equinox_pitch=SimpleNamespace(x=0.), equinox_gas_release_t=0.)


def run(c, seconds, launch=LAUNCH, paused=False, request=0.07, long_active=True, kph=7.):
  return [cc.EquinoxPedalController.equinox_pedal_limit(c, 0. if paused else request, paused, kph / 3.6, 0.2, long_active, 0. if paused else launch)
          for _ in range(round(seconds / DT))]


def released(launch=LAUNCH, seconds=1.5, braked=1., **kw):
  c = car(**kw)
  run(c, braked, paused=True)
  return run(c, seconds, launch)


def test_leaving_lead_lets_the_launch_pedal_in_after_the_hold_at_a_limited_rate():
  pedal = released()
  assert all(p == 0. for p in pedal[:4])                                   # the 0.2 s hold stays
  assert max(b - a for a, b in zip(pedal, pedal[1:], strict=False)) <= cc.EQUINOX_RESTART_RISE_PER_S * DT + 1e-9
  assert pedal[-1] == max(pedal) == CAP < LAUNCH
  assert released(launch=0.12)[-1] == 0.12


def test_without_a_leaving_lead_or_the_launch_assist_nothing_changes():
  plain = released(launch=0.)
  assert max(plain) <= 0.07
  assert released(v_rel=0.5) == released(launch=0., v_rel=0.5)
  assert released(distance=0.) == released(launch=0., distance=0.)


def test_a_flicker_is_not_enough():
  c = car(v_rel=0.)
  run(c, 1., paused=True)
  out = []
  for i in range(30):
    c.equinox_lead_v_rel = 2. if i % 4 == 0 else 0.
    out += run(c, DT)
  assert max(out) <= 0.07


def test_stays_while_catching_up_and_ends_with_the_launch_or_the_brake():
  c = car()
  run(c, 1., paused=True)
  run(c, 1.)
  c.equinox_lead_v_rel = 0.2
  assert min(run(c, 0.4)) == CAP                                           # no dip
  assert run(c, DT, launch=0.)[0] <= 0.07                                  # the launch assist cancelled
  run(c, 0.2)
  assert run(c, DT, paused=True) == [0.] and not c.equinox_restart


def test_closing_in_ends_it_for_the_window():
  c = car()
  run(c, 1., paused=True)
  run(c, 1.)
  c.equinox_lead_v_rel = -0.1
  assert run(c, DT)[0] <= 0.07
  c.equinox_lead_v_rel = 2.
  assert max(run(c, 0.4)) <= 0.07


def test_not_while_openpilot_is_off_the_pedal():
  c = car()
  run(c, 1., paused=True)
  assert max(run(c, 1., request=0., long_active=False)) == 0.


TestEquinoxRestart = pytest.collect(globals())
