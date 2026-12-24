from collections import defaultdict
from types import SimpleNamespace

import pytest

from cereal import car, custom, log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gm.interface import CarInterface
from opendbc.car.tests.test_car_interfaces import TOGGLES

from openpilot.frogpilot.controls.lib.equinox_steer_cutoff import EquinoxSteerCutoff
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.common.params import Params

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


class Bench:
  """The real CarController with its own frames looped back one frame later, and a camera counter that is in step."""
  def __init__(self, car_model="CHEVROLET_EQUINOX_CC"):
    CP = CarInterface.get_non_essential_params(car_model)
    FPCP = CarInterface.get_frogpilot_params(car_model, gen_empty_fingerprint(), [], CP, TOGGLES)
    self.cc = CarInterface(CP, FPCP).CC
    self.cc.frogpilot_toggles = TOGGLES
    self.cs = SimpleNamespace(buttons_counter=0, cam_lka_steering_cmd_counter=0, cruise_main_off_seen=True, equinox_main_paused=True,
                              loopback_lka_steering_cmd_ts_nanos=0,
                              loopback_lka_steering_cmd_updated=False, out=structs.CarState(), pscm_status=defaultdict(int),
                              pt_lka_steering_cmd_counter=0)
    self.frame = 0
    self.sent = []      # (frame, active, torque)
    self.pending = False

  def step(self, lat_active, torque=0.3, cam=None):
    self.frame += 1
    now = self.frame * 10_000_000
    self.cs.loopback_lka_steering_cmd_updated = self.pending
    if self.pending:
      self.cs.loopback_lka_steering_cmd_ts_nanos = now - 3_000_000
    self.cs.cam_lka_steering_cmd_counter = (self.cc.lka_steering_cmd_counter + self.pending - 1) % 4 if cam is None else cam
    control = structs.CarControl(enabled=True, latActive=lat_active)
    control.actuators.torque = torque if lat_active else 0.
    _, can_sends = self.cc.update(control.as_reader(), self.cs, now)
    self.pending = False
    for addr, dat, _ in can_sends:
      if addr == 0x180:
        self.sent.append((self.frame, dat[0] >> 3 & 1, (dat[0] & 7) << 8 | dat[1]))
        self.pending = True


@pytest.mark.parametrize("on_frames", range(200, 212))
def test_release_follows_the_last_torque(on_frames):
  bench = Bench()
  for _ in range(on_frames):
    bench.step(True)
  for _ in range(150):
    bench.step(False)
  last = [s for s in bench.sent if s[1]][-1]
  after = [s for s in bench.sent if not s[1] and s[0] > last[0]]
  assert last[2] != 0 and after[0][2] == 0
  assert after[0][0] - last[0] <= 4                      # 30-40 ms
  assert after[-1][0] - after[-2][0] >= 10               # back to the inactive rate later


def test_controlsd_uses_the_cutoff():
  for model, expected in (("CHEVROLET_EQUINOX_CC", False), ("CHEVROLET_EQUINOX", True)):
    CP = CarInterface.get_non_essential_params(model)
    CP.minSteerSpeed = MIN
    params = Params()
    params.put("CarParams", CP.to_bytes())
    params.put("FrogPilotCarParams", custom.FrogPilotCarParams.new_message().to_bytes())
    controlsd = Controls()
    controlsd.sm.data["frogpilotCarState"] = custom.FrogPilotCarState.new_message(alwaysOnLateralAllowed=True)
    controlsd.sm.data["frogpilotPlan"] = custom.FrogPilotPlan.new_message(lateralCheck=True)
    controlsd.sm.data["selfdriveState"] = log.SelfdriveState.new_message(active=True, enabled=True)
    for v_kph, a_ego, lat_active in ((20., -1.6, True), (10.4, -1.6, expected), (9.9, -1.6, False)):
      controlsd.sm.data["carState"] = car.CarState.new_message(vEgo=v_kph * KPH, aEgo=a_ego)
      assert controlsd.state_control()[0].latActive == lat_active, (model, v_kph)
