"""Equinox custom: the pedal while engine braking (equinox_gm_tune.py). When to brake is the planner's, not ported yet."""
from types import SimpleNamespace

from openpilot.common.pid import PIDController
from openpilot.frogpilot.car.tunes import equinox_gm_tune as cc
from openpilot.frogpilot.common.tests import equinox_cases as pytest

V = 50. / 3.6


def test_ceiling_is_bounded():
  for kph in range(25, 140, 5):
    v = kph / 3.6
    hold = cc.equinox_engine_brake_ceiling(v, 0., 1., 0.)
    offset = cc.EquinoxPedalController.calc_pedal_command(0., v)
    assert abs(hold - offset) < 1e-3 if kph <= 45 else offset < hold < offset + 0.05     # the measured hold on faster roads
    assert abs(cc.equinox_engine_brake_ceiling(v, 0., 1., 0.35) - 0.65 * hold) < 1e-9
    assert cc.equinox_engine_brake_ceiling(v, 0., 9., 9.) >= 0.5 * hold - 1e-9      # never fully off
    assert cc.equinox_engine_brake_ceiling(v, 0.04, 1., 0.) > hold
    last = hold
    for pitch in (-0.01, -0.02, -0.04, -0.06, -0.3):                                # downhill: less, but never under half
      c = cc.equinox_engine_brake_ceiling(v, pitch, 1., 0.)
      assert 0.5 * hold - 1e-9 <= c <= last and c < hold
      assert cc.equinox_engine_brake_ceiling(v, pitch, 1., 0.5) >= 0.5 * hold - 1e-9
      last = c


def pedal_car():
  c = SimpleNamespace(equinox_rise_scale=1.15, equinox_lead_distance=0., equinox_lead_v_rel=0., equinox_pedal_last=0.2, equinox_post_brake=False,
                      equinox_post_brake_t=0., equinox_restart_t=0., equinox_restart=False, equinox_restart_done=False, equinox_eb_strength=0., equinox_eb_depth=0., equinox_eb_ceiling=None, equinox_eb_release_t=None, equinox_eb_holding=False, equinox_eb_holding_t=0., equinox_pitch=SimpleNamespace(x=0.), equinox_gas_release_t=0.)
  c.limit = lambda pedal, accel=0.3, paused=False, long_active=True, launch=0.: \
    cc.EquinoxPedalController.equinox_pedal_limit(c, pedal, paused, V, accel, long_active, launch)
  return c


def test_pedal_only_comes_down():
  free, held = pedal_car(), pedal_car()
  held.equinox_eb_strength, held.equinox_eb_depth = 1., 0.35
  last, floor = 0.2, cc.equinox_engine_brake_ceiling(V, 0., 1., 0.35)
  for i in range(100):
    request = 0.2 + 0.1 * (i % 7 == 0)
    a, b = free.limit(request), held.limit(request)
    assert b <= a + 1e-9 and last - b <= 0.2 * 0.04 + 1e-9
    last = b
  assert abs(last - floor) < 1e-9
  assert held.limit(0., accel=-1.) == 0.                 # a real deceleration request still takes the pedal off at once
  held.equinox_pedal_last = 0.1
  assert held.limit(0.05) <= 0.1                         # and it never lifts a lower request
  assert held.limit(0.2, paused=True) == 0. and held.equinox_eb_ceiling is None


def test_holding_only_while_the_pedal_is_held_down():
  c = pedal_car()
  c.equinox_pedal_last = 0.05
  c.equinox_eb_strength = 1.
  for _ in range(50):
    c.limit(0.05)
    assert not c.equinox_eb_holding                      # on, but the request is already under the ceiling
  for _ in range(100):
    c.limit(0.3)
  assert c.equinox_eb_holding
  c.equinox_eb_strength = 0.
  c.limit(0.3)
  assert c.equinox_eb_holding                            # kept for 0.5 s, so the icon does not flicker
  for _ in range(13):
    c.limit(0.3)
  assert not c.equinox_eb_holding
  for kw in ({"paused": True}, {"long_active": False}):
    c.equinox_eb_strength = 1.
    for _ in range(50):
      c.limit(0.3)
    assert c.equinox_eb_holding
    c.limit(0.3, **kw)
    assert not c.equinox_eb_holding, kw


def test_strength_zero_changes_nothing():
  a, b = pedal_car(), pedal_car()
  b.equinox_eb_depth = 0.5
  for i in range(200):
    request = 0.15 + 0.1 * ((i // 20) % 2)
    assert a.limit(request) == b.limit(request)


def test_pedal_returns_gently_on_a_free_road_only():
  def back(lead, held=True):
    """pedal gained in the first step after the ceiling lets go, and the steps until it is at the request"""
    c = pedal_car()
    c.equinox_lead_distance = lead
    c.equinox_pedal_last = 0.1
    if held:
      c.equinox_eb_strength = 1.
      for _ in range(50):
        c.limit(0.3)
      c.equinox_eb_strength = 0.
    start, first, n = c.equinox_pedal_last, None, 0
    while c.equinox_pedal_last < 0.3 - 1e-9:
      p = c.limit(0.3)
      first = p - start if first is None else first
      n += 1
      assert n < 200
    before = c.equinox_pedal_last
    return first, c.limit(0.5) - before      # and the next rise, once it has caught up

  full, near = 0.35 * 1.15 * 0.04, 0.12 * 1.15 * 0.04
  for lead, first, later in ((0., full / 2, full), (60., full / 2, full), (20., near, near)):
    a, b = back(lead)
    assert abs(a - first) < 1e-9 and abs(b - later) < 1e-9
  assert abs(back(0., held=False)[0] - full) < 1e-9     # no engine braking before: as ever


def test_gentle_return_ends():
  c = pedal_car()
  c.equinox_eb_strength = 1.
  for _ in range(50):
    c.limit(0.3)
  c.equinox_eb_strength = 0.
  c.limit(0.3)
  assert c.equinox_eb_release_t is not None
  c.limit(0., paused=True)
  assert c.equinox_eb_release_t is None                 # the brake has its own window
  c = pedal_car()
  c.equinox_eb_release_t, c.equinox_pedal_last = 0., 0.
  for i in range(80):
    c.limit(c.equinox_pedal_last + 0.5)
  assert c.equinox_eb_release_t is None                 # 3 s at most


def test_no_surge_after_the_ceiling():
  """The integrator is held while the ceiling is on the pedal, otherwise the car shoots past the request afterwards."""
  def peak(freeze):
    car, pid = pedal_car(), PIDController(([0.], [0.]), ([0., 3., 6., 35.], [0.125, 0.175, 0.225, 0.33]), rate=100)
    pid.set_limits(2., -4.)
    hold = cc.equinox_engine_brake_ceiling(V, 0., 0., 0.)
    car.equinox_pedal_last = pedal = lag = hold
    car.equinox_lead_distance = 25.
    a = out = 0.
    top = -9.
    for i in range(2200):
      t = i * 0.01 - 8.
      on = 0. <= t < 4.
      car.equinox_eb_strength, car.equinox_eb_depth = (1., 0.35) if on else (0., 0.)
      holds = on and cc.EquinoxPedalController.equinox_engine_brake_holds(out, V, 0., 1., 0.35)
      out = pid.update(0.4 - a, speed=V, feedforward=0.1, freeze_integrator=freeze and holds and 0.4 > a)
      if i % 4 == 0:
        pedal = car.limit(cc.EquinoxPedalController.calc_pedal_command(out, V), accel=out)
      lag += (pedal - lag) * 0.01 / 0.35
      a = (lag - hold) * 5.
      top = max(top, a) if t >= 4. else top
    return top - 0.4
  assert peak(True) < 0.3 < peak(False)


TestEquinoxEngineBrakePedal = pytest.collect(globals())
