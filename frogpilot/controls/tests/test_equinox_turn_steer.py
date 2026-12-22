from types import SimpleNamespace

import pytest

from openpilot.common.pid import PIDController
from openpilot.frogpilot.controls.lib import neural_network_feedforward as nnff

DT = 0.01
LAT_ACCEL_FACTOR = 2.5


def controller(i=0., offset=0.):
  c = nnff.LatControlNNFF.__new__(nnff.LatControlNNFF)
  c.dt = DT
  c.pid = PIDController(1.0, 0.3, 0.0, pos_limit=1.0, neg_limit=-1.0, rate=1 / DT)
  c.pid.i = i
  c.torque_params = None
  c.torque_from_lateral_accel = lambda lat_accel, params: lat_accel / LAT_ACCEL_FACTOR
  c.equinox_lat_accel_offset = offset
  c.equinox_turn_i_base = None
  return c


def step(c, error, curvature, v_kph=22., ff=0., pressed=False, limited=False, seconds=DT):
  CS = SimpleNamespace(vEgo=v_kph / 3.6, steeringPressed=pressed)
  for _ in range(round(seconds / DT)):
    out_ff, freeze, err = c.equinox_adjust(ff, limited or pressed or CS.vEgo < 5, error, CS, limited, curvature)
    out = c.pid.update(err, feedforward=out_ff, speed=CS.vEgo, freeze_integrator=freeze)
  return float(out)


@pytest.mark.parametrize("side", [1., -1.])
@pytest.mark.parametrize("v_kph", [12., 22., 29.])
def test_short_turn_reaches_the_limit(side, v_kph):
  # 12-22 31--1774 s: feedforward 0.8, error 0.13, integrator 0.15 against the turn, wheel not moving
  c = controller(i=-0.15 * side)
  assert abs(step(c, 0.13 * side, 0.05 * side, v_kph, ff=0.8 * side, seconds=0.5)) == pytest.approx(1.0)
  assert abs(c.pid.i) <= 0.3


def test_left_and_right_are_the_same():
  a, b = controller(i=0.1), controller(i=-0.1)
  assert step(a, -0.1, -0.04, ff=-0.4, seconds=0.3) == pytest.approx(-step(b, 0.1, 0.04, ff=0.4, seconds=0.3))


def test_no_extra_gain_past_the_plan_or_with_hands_on():
  assert step(controller(), -0.1, 0.05, seconds=DT) == pytest.approx(-0.1, abs=0.01)
  assert step(controller(), 0.1, 0.05, pressed=True, seconds=1.) == pytest.approx(0.1)


@pytest.mark.parametrize("curvature,v_kph", [(0.005, 22.), (0.05, 31.), (0.05, 60.)])
def test_nothing_changes_on_the_road(curvature, v_kph):
  c, plain = controller(i=0.1), PIDController(1.0, 0.3, 0.0, pos_limit=1.0, neg_limit=-1.0, rate=1 / DT)
  plain.i = 0.1
  for _ in range(100):
    expected = plain.update(0.1, feedforward=0.2, speed=v_kph / 3.6)
  assert step(c, 0.1, curvature, v_kph, ff=0.2, seconds=1.) == pytest.approx(float(expected))


def test_offset_kept_while_it_helps():
  # offset -0.31 m/s^2 is a push to the right (+)
  push = 0.31 / LAT_ACCEL_FACTOR
  assert step(controller(offset=-0.31), 0., 0.05, 15.) == pytest.approx(push)
  assert step(controller(offset=-0.31), 0., -0.05, 15.) == pytest.approx(0.)
  assert step(controller(offset=-0.31), 0., -0.05, 40.) == pytest.approx(push)
  assert step(controller(offset=-0.31), 0., 0.) == pytest.approx(push)


def test_no_windup_while_the_command_is_limited():
  c = controller(i=-0.1)
  step(c, 0.2, 0.05, limited=True, seconds=1.)
  assert c.pid.i == pytest.approx(0.)          # let go of the opposing value, nothing more


def test_integrator_returns_after_the_turn():
  c = controller(i=0.1)
  step(c, 0.1, 0.05, seconds=2.)
  assert c.pid.i > 0.2
  step(c, 0., 0., seconds=3.)
  assert c.pid.i == pytest.approx(0.1, abs=2e-3)
  assert c.equinox_turn_i_base is None
