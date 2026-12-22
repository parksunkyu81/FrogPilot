from types import SimpleNamespace

import pytest

from openpilot.frogpilot.controls.lib import neural_network_feedforward as nnff


def controller(monkeypatch, fingerprint):
  monkeypatch.setattr(nnff, "get_nn_model", lambda *args: None)
  torque = SimpleNamespace(friction=0.05, latAccelFactor=2.5, latAccelOffset=0., steeringAngleDeadzoneDeg=0.)
  torque.as_builder = lambda: SimpleNamespace(**{k: v for k, v in vars(torque).items() if k != "as_builder"})
  CP = SimpleNamespace(steerLimitTimer=0.4, carFingerprint=fingerprint, carFw=[], steerActuatorDelay=0.1,
                       lateralTuning=SimpleNamespace(torque=torque))
  CI = SimpleNamespace(torque_from_lateral_accel=lambda: (lambda accel, params: accel / params.latAccelFactor))
  return nnff.LatControlNNFF(CP, CI, 0.01), torque


@pytest.mark.parametrize("fingerprint, friction", [("CHEVROLET_EQUINOX_CC", nnff.EQX_FRICTION), ("CHEVROLET_VOLT", 0.05)])
def test_friction_only_changes_on_the_equinox(monkeypatch, fingerprint, friction):
  lac, stock = controller(monkeypatch, fingerprint)
  assert lac.torque_params.friction == friction
  assert stock.friction == 0.05


def test_custom_friction_still_wins(monkeypatch):
  lac, _ = controller(monkeypatch, "CHEVROLET_EQUINOX_CC")
  lac.update_live_torque_params(2.5, 0., 0.06)
  assert lac.torque_params.friction == 0.06
