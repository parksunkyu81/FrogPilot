"""Equinox custom: the pedal level, not the driving model, says how hard the car speeds up on a free road (equinox_free_road.py)."""
from types import SimpleNamespace as N
from unittest import mock

import numpy as np

from opendbc.car.gm.values import CAR as GM, GMFlags
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_free_road as fr
from openpilot.frogpilot.selfdrive.controls.lib.equinox_pedal_level import mid_ceiling
from openpilot.frogpilot.selfdrive.controls.tests.test_equinox_longitudinal_planner import ON, lead, scene
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp

Source = log.LongitudinalPlan.LongitudinalPlanSource
V = 50. / 3.6
FREE = {"active": True, "v_ego": V, "lat_accel": 0., "lead_present": False, "lead_distance": 0., "lead_v_rel": 0., "red_light": False,
        "model_accel": .2, "model_stop": False, "e2e_accel": .25, "cruise_accel": .75}


def run(seconds=3., road=None, **change):
  road = road or fr.EquinoxFreeRoad()
  for _ in range(round(seconds / DT_MDL)):
    out = road.update(**{**FREE, **change})
  return out


def test_raised_to_the_cruise_plan_on_a_free_road():
  assert run() == pytest.approx(.75)
  assert .25 < run(fr.RISE_S / 2.) < .6          # not at once


@pytest.mark.parametrize("change", [
  {"active": False}, {"model_accel": 0.}, {"model_accel": -.3, "e2e_accel": -.3}, {"model_accel": .04}, {"model_stop": True}, {"red_light": True},
  {"v_ego": 15. / 3.6}, {"lat_accel": -2.}, {"lead_present": True, "lead_distance": 3. * V}, {"lead_present": True, "lead_distance": 90., "lead_v_rel": -4.},
])
def test_the_models_plan_stays(change):
  assert run(**change) == {**FREE, **change}["e2e_accel"]


def test_a_far_car_that_does_not_come_nearer_is_no_reason():
  assert run(lead_present=True, lead_distance=5. * V, lead_v_rel=0.) == pytest.approx(.75)


def test_never_lowered():
  for cruise_accel in (-.5, 0., .2):             # a camera, a turn, the set speed
    assert run(cruise_accel=cruise_accel) == .25


def test_gone_at_once_when_the_model_wants_to_slow():
  road = fr.EquinoxFreeRoad()
  run(road=road)
  assert road.update(**{**FREE, "model_accel": -.01, "e2e_accel": -.01}) == -.01
  assert road.update(**FREE) < .3                # and back from the start


def test_let_go_quickly_but_not_in_a_step():
  road = fr.EquinoxFreeRoad()
  before = run(road=road)
  near = {"lead_present": True, "lead_distance": 2. * V}
  assert before - .1 < run(DT_MDL, road, **near) < before
  assert run(fr.FALL_S, road, **near) == pytest.approx(.25)


class NoLogFiles(lp.EquinoxLongitudinalPlanner):
  def __init__(self):
    super().__init__(log_files=False)


class Planner:
  """openpilot's own longitudinal planner. The plan for cars ahead is a stand-in: it always wants lead_accel."""
  def __init__(self, fingerprint=GM.CHEVROLET_EQUINOX_CC, lead_accel=1.5):
    CP = car.CarParams.new_message(carFingerprint=fingerprint, flags=int(GMFlags.PEDAL_LONG), openpilotLongitudinalControl=True,
                                   longitudinalActuatorDelay=.3)
    t = np.array(lp.T_IDXS_MPC)
    mpc = mock.Mock(source=Source.lead0, crash_cnt=0, solve_time=0., accel_min=lp.ACCEL_MIN, v_solution=V + lead_accel * t, a_solution=np.full(len(t), lead_accel),
                    j_solution=np.zeros(len(t) - 1))
    with mock.patch.object(lp, "LongitudinalMpc", lambda dt: mpc), mock.patch.object(lp, "EquinoxLongitudinalPlanner", NoLogFiles):
      self.planner = lp.LongitudinalPlanner(CP, init_v=V)

  def drive(self, seconds=5., **kwargs):
    sm = scene(V, **kwargs)
    sm["carState"].vCruise = 90.
    sm["controlsState"].forceDecel, sm["controlsState"].longControlState = False, lp.LongCtrlState.pid
    model = sm["modelV2"]
    model.position = N(x=[V * x for x in lp.ModelConstants.T_IDXS], t=lp.ModelConstants.T_IDXS)
    model.orientationRate = N(z=[0.] * 33)
    sm["vehicleParameters"] = N(roll=0.)
    sm.alive["vehicleParameters"] = sm.valid["vehicleParameters"] = True
    toggles = N(**ON)
    with mock.patch.object(self.planner.frogpilot_longitudinal_planner, "update", self.limits):
      for _ in range(round(seconds / DT_MDL)):
        self.planner.update(sm, toggles)
    return float(self.planner.output_a_target)

  def limits(self, jerk_factor, max_acceleration, min_acceleration, sm, t_follow, v_cruise, toggles):
    plan = self.planner.frogpilot_longitudinal_planner
    plan.jerk_factor, plan.max_acceleration, plan.min_acceleration, plan.t_follow, plan.v_cruise = jerk_factor, max_acceleration, min_acceleration, t_follow, v_cruise


def test_the_whole_planner_speeds_up_by_the_pedal_level():
  planner = Planner()
  assert planner.drive(accel=.2) == pytest.approx(mid_ceiling(V), abs=.02)
  assert planner.planner.mpc.source == Source.cruise
  assert planner.drive(DT_MDL, accel=-.4) < -.2                                      # the model slows: at once
  with mock.patch.object(lp.EquinoxLongitudinalPlanner, "update_free_road", lambda self, sm, active, model_accel, e2e_accel, cruise_accel: e2e_accel):
    assert Planner().drive(accel=.2) < .45                                           # openpilot's own


def test_the_whole_planner_keeps_the_plan_for_a_car_ahead():
  assert Planner(lead_accel=.1).drive(accel=.2, lead_one=lead(5. * V, V, V)) == pytest.approx(.1, abs=.02)
  assert Planner().drive(accel=.2, lead_one=lead(2. * V, V, V)) < .45


def test_a_failure_leaves_the_models_plan():
  planner = Planner()
  with mock.patch.object(fr.EquinoxFreeRoad, "update", side_effect=ValueError):
    assert planner.drive(accel=.2) < .45
  assert planner.planner.equinox_planner.free_road is None


TestEquinoxFreeRoad = pytest.collect(globals())
