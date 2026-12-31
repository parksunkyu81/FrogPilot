"""FrogPilotVCruise hands the planner twice the gap to the curve speed out of a curve (equinox_corner.EquinoxCurveExit)."""
from types import SimpleNamespace

import numpy as np

from cereal import car, custom, log
from openpilot.frogpilot.controls.lib.equinox_corner import EquinoxCurveExit
from openpilot.frogpilot.controls.lib.frogpilot_vcruise import FrogPilotVCruise

V_EGO, CURVE_SPEED = 8.5, 9.5


def planner_speed(curvature_ahead, curve_speed=CURVE_SPEED, other=None, equinox=True, frames=20):
  vc = FrogPilotVCruise.__new__(FrogPilotVCruise)
  quiet = SimpleNamespace(update=lambda *a, **k: None)
  vc.csc = SimpleNamespace(profile_learner=quiet, update_target=lambda v_cruise, v_ego: curve_speed, target=None)
  vc.slc = SimpleNamespace(reset=lambda: None)
  vc.equinox_atc = SimpleNamespace(update=lambda *a: None, cap_kph=0., finish_slowdown=lambda applied: None)
  vc.equinox_speed = SimpleNamespace(update=lambda *a: None, target=other, atc_applied=False)
  vc.equinox_curve_exit = EquinoxCurveExit()
  vc.frogpilot_planner = SimpleNamespace()
  t = np.linspace(0., 10., 33) ** 2 / 10.
  model = log.ModelDataV2.new_message()
  model.velocity.x = [V_EGO] * 33
  model.position.x, model.position.y = (V_EGO * t).tolist(), [0.] * 33
  model.orientationRate.z = (np.interp(t, [0., 4.], [0.013, curvature_ahead]) * V_EGO).tolist()
  sm = {"modelV2": model, "carState": car.CarState.new_message(vCruiseCluster=80., vEgoCluster=V_EGO), "equinoxNavi": custom.EquinoxNavi.new_message(),
        "controlsState": log.ControlsState.new_message(desiredCurvature=0.013), "selfdriveState": log.SelfdriveState.new_message()}
  toggles = SimpleNamespace(curve_speed_controller=True, speed_limit_controller=False, show_speed_limits=False, taco_tune=False,
                            force_stops=False, equinox_camera=False, equinox_pedal=equinox)
  for _ in range(frames):
    out = vc.update(True, None, False, 80. / 3.6, V_EGO, sm, toggles)
  return out, vc


def test_out_of_the_curve():
  out, vc = planner_speed(0.002)
  assert np.isclose(out, 10.5)
  assert vc.csc_controlling_speed and vc.csc_target == CURVE_SPEED                  # the HUD and the plan's limits keep the curve speed


def test_unchanged_elsewhere():
  assert planner_speed(0.02)[0] == CURVE_SPEED                                      # tighter ahead
  assert planner_speed(0.002, curve_speed=8.)[0] == 8.                              # slowing down
  assert planner_speed(0.002, equinox=False)[0] == CURVE_SPEED
  assert planner_speed(0.002, other=9.8)[0] == 9.8 and planner_speed(0.002, other=9.)[0] == 9.
