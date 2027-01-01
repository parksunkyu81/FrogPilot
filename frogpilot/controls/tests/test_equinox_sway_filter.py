import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.frogpilot.controls.lib import equinox_sway_filter as sway
from openpilot.frogpilot.controls.lib import neural_network_feedforward as nnff

KPH = 1. / 3.6
DT = .01


def swing(freq, v_kph, seconds=20., size=.3, steady=.1):
  """A command swinging at freq: how much of the swing comes out, and how late it is (degrees)."""
  f = sway.EquinoxSwayFilter(DT)
  t = np.arange(round(seconds / DT)) * DT
  out = np.array([f.update(steady + size * math.sin(2 * math.pi * freq * x), v_kph * KPH) for x in t])
  last = t >= seconds - 10.                       # whole swings for the frequencies used here
  part = 2. * np.mean((out[last] - out[last].mean()) * np.exp(-2j * math.pi * freq * t[last])) / size * 1j
  return abs(part), -math.degrees(np.angle(part)), out[last].mean()


def test_the_sway_is_taken_out_and_slow_steering_is_not():
  assert swing(sway.FREQ, 100.)[0] == pytest.approx(sway.LEFT, abs=.01)
  assert all(swing(f, 100.)[0] < .35 for f in (1.2, 1.3, 1.4, 1.5, 1.6))
  size, late, steady = swing(.1, 100.)
  assert size > .95 and 0. < late / 360. / .1 < .4          # seconds
  assert steady == pytest.approx(.1, abs=1e-3)
  assert swing(10., 100.)[0] > .9


@pytest.mark.parametrize("v_kph", [0., 30., 60., 80.])
def test_nothing_changes_up_to_80(v_kph):
  f = sway.EquinoxSwayFilter(DT)
  for i in range(500):
    torque = .8 * math.sin(i * .08) + .1 * (i % 7)
    assert f.update(torque, v_kph * KPH) == torque


def test_comes_in_gradually_with_speed():
  left = [swing(1.3, v)[0] for v in (80., 84., 88., 92., 95., 110.)]
  assert all(a > b for a, b in zip(left[:-2], left[1:-1], strict=True))
  assert left[-1] == pytest.approx(left[-2])


def test_a_steady_command_passes_from_the_first_step():
  f = sway.EquinoxSwayFilter(DT)
  assert all(f.update(-.4, 100. * KPH) == pytest.approx(-.4) for _ in range(300))


def test_reset_and_a_bad_number_leave_nothing_behind():
  f = sway.EquinoxSwayFilter(DT)
  for _ in range(50):
    f.update(.9, 100. * KPH)
  f.reset()
  assert f.update(-.2, 100. * KPH) == pytest.approx(-.2)
  assert math.isnan(f.update(float("nan"), 100. * KPH))
  assert f.update(.3, 100. * KPH) == pytest.approx(.3)


def controller(monkeypatch, fingerprint="CHEVROLET_EQUINOX_CC"):
  monkeypatch.setattr(nnff, "get_nn_model", lambda *args: None)
  torque = SimpleNamespace(friction=.05, latAccelFactor=2.5, latAccelOffset=0., steeringAngleDeadzoneDeg=0.)
  torque.as_builder = lambda: SimpleNamespace(**{k: v for k, v in vars(torque).items() if k != "as_builder"})
  CP = SimpleNamespace(steerLimitTimer=.4, carFingerprint=fingerprint, carFw=[], steerActuatorDelay=.1,
                       lateralTuning=SimpleNamespace(torque=torque))
  CI = SimpleNamespace(torque_from_lateral_accel=lambda: (lambda accel, params: accel / params.latAccelFactor))
  return nnff.LatControlNNFF(CP, CI, DT)


def drive(c, v_kph, wheel, plan=0., seconds=6.):
  """The whole steering controller with the wheel swinging at 1.3 Hz, wheel degrees to each side."""
  VM = SimpleNamespace(calc_curvature=lambda angle, v, roll: angle / 45.)
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  toggles = SimpleNamespace(nnff=False, nnff_lite=False)
  out, logs = [], []
  for i in range(round(seconds / DT)):
    CS = SimpleNamespace(steeringAngleDeg=wheel * math.sin(2 * math.pi * 1.3 * i * DT), steeringRateDeg=0., vEgo=v_kph * KPH,
                         aEgo=0., steeringPressed=False)
    torque, _, pid_log = c.update(True, CS, VM, params, False, plan, False, .3, None, None, toggles)
    out.append(torque)
    logs.append(pid_log)
  return np.array(out), logs


def test_the_controller_answers_the_sway_less(monkeypatch):
  with_filter, logs = drive(controller(monkeypatch), 100., 1.)
  c = controller(monkeypatch)
  c.equinox_sway_filter = None
  without, _ = drive(c, 100., 1.)
  assert np.ptp(with_filter[300:]) < .35 * np.ptp(without[300:])
  assert logs[-1].output == pytest.approx(with_filter[-1], abs=1e-6)       # the log has what is sent


@pytest.mark.parametrize("fingerprint, v_kph", [("CHEVROLET_EQUINOX_CC", 75.), ("CHEVROLET_VOLT", 100.)])
def test_the_controller_is_as_it_was_under_80_and_on_other_cars(monkeypatch, fingerprint, v_kph):
  c = controller(monkeypatch, fingerprint)
  assert (c.equinox_sway_filter is None) == (fingerprint == "CHEVROLET_VOLT")
  plain = controller(monkeypatch, fingerprint)
  plain.equinox_sway_filter = None
  assert np.array_equal(drive(c, v_kph, 2.)[0], drive(plain, v_kph, 2.)[0])


def test_the_full_command_and_its_warning_stay(monkeypatch):
  out, logs = drive(controller(monkeypatch), 100., 0., plan=.02)
  assert abs(out[-1]) == pytest.approx(1., abs=1e-3) and max(abs(out)) <= 1.
  assert logs[-1].saturated


def test_the_controller_forgets_it_when_the_steering_stops(monkeypatch):
  c = controller(monkeypatch)
  drive(c, 100., 2., seconds=1.)
  c.reset()
  assert c.equinox_sway_filter.state is None
