from openpilot.common.pid import PIDController
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib.equinox_pedal_resume import MAX_S, MIN_SPEED_MS, EquinoxCeilingRelease, EquinoxPedalResume

DT = 0.01
V = 25. / 3.6


def run(resume, pedals, v=V, request=1.):
  return [resume.update(True, v, p, request, DT) for p in pedals]


def ramp(seconds, rate=0.2, hold=0.3):
  """The pedal as sent: 25 Hz steps, held at zero, then rising."""
  return [max(0., (i // 4 * 4 * DT - hold) * rate) for i in range(int(seconds / DT))]


def test_ends_at_the_request_while_still_rising():
  up = ramp(1.5)
  held = run(EquinoxPedalResume(), up, request=0.155)
  assert all(h == (p < 0.145) for h, p in zip(held, up, strict=True))


def test_holds_until_the_pedal_stops_rising():
  r = EquinoxPedalResume()
  up = ramp(1.3)
  assert all(run(r, up))
  assert not run(r, [up[-1]] * 20)[-1]
  assert not any(run(r, [up[-1] + i * 1e-3 for i in range(50)]))  # a later rise does not start it again


def test_slowest_limited_rise_is_not_taken_as_caught_up():
  assert all(run(EquinoxPedalResume(), ramp(2.5, rate=0.12 * 0.5 * 0.5)))


def test_no_pedal_asked_for():
  assert not run(EquinoxPedalResume(), [0.] * 70)[-1]


def test_time_limit():
  assert not run(EquinoxPedalResume(), ramp(MAX_S + 0.1))[-1]


def test_launches_are_unchanged():
  assert not any(run(EquinoxPedalResume(), ramp(1.), v=MIN_SPEED_MS - 0.1))


def test_a_press_let_go_just_under_10_kph_counts():
  r = EquinoxPedalResume()
  up = ramp(1.2)
  assert all(run(r, up[:50], v=8.8 / 3.6))
  assert all(run(r, up[50:], v=8.1 / 3.6))     # 00000062 1432 s: the car slows on while the pedal comes back


def test_a_launch_that_passes_the_speed_does_not_start_it():
  r = EquinoxPedalResume()
  assert not any(r.update(True, i * DT * 2., p, 1., DT) for i, p in enumerate(ramp(2.)))


def test_new_press_starts_again():
  r = EquinoxPedalResume()
  run(r, [0.1] * 50)
  assert not r.active
  assert not r.update(False, V, 0., 1., DT)
  assert r.update(True, V, 0., 1., DT)


def test_integrator_only_moves_down_when_frozen():
  def step(error, freeze):
    pid = PIDController(0., 0.2, rate=100)
    pid.i = 0.1
    pid.update(error, freeze_integrator=freeze and error > 0.)
    return pid.i
  assert step(1., True) == 0.1
  assert step(-1., True) < 0.1
  assert step(1., False) > 0.1


def test_ceiling_release_holds_until_the_pedal_is_back():
  r = EquinoxCeilingRelease()
  assert not r.update(True, False, 0.1, 0.4, DT)         # never held: nothing to do
  assert r.update(True, True, 0.15, 0.4, DT)
  up = [0.15 + p for p in ramp(1.5, hold=0.1)]
  assert all(r.update(True, False, p, 0.4, DT) == (p < 0.39) for p in up)
  assert not r.update(True, False, 0.15, 0.4, DT)        # over until the next ceiling


def test_ceiling_release_always_ends():
  r = EquinoxCeilingRelease()
  r.update(True, True, 0.15, 0.4, DT)
  assert not [r.update(True, False, 0.15, 0.4, DT) for _ in range(25)][-1]      # the pedal settled under the request
  r.update(True, True, 0.15, 9., DT)
  assert not [r.update(True, False, p, 9., DT) for p in ramp(MAX_S + 0.1)][-1]
  r.update(True, True, 0.15, 0.4, DT)
  assert not r.update(False, True, 0.15, 0.4, DT)


TestEquinoxPedalResume = pytest.collect(globals())
