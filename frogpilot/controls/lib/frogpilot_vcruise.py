#!/usr/bin/env python3
import time

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import CRUISE_MIN_ACCEL

from openpilot.frogpilot.common import frogpilot_utilities, frogpilot_variables
from openpilot.frogpilot.controls.lib.curve_speed_controller import CurveSpeedController
from openpilot.frogpilot.controls.lib.equinox_atc import EquinoxAtc, navi_fresh
from openpilot.frogpilot.controls.lib.equinox_corner import EquinoxCurveExit
from openpilot.frogpilot.controls.lib.equinox_speed_limiter import EquinoxSpeedLimiter
from openpilot.frogpilot.controls.lib.speed_limit_controller import SpeedLimitController

class FrogPilotVCruise:
  def __init__(self, FrogPilotPlanner):
    self.frogpilot_planner = FrogPilotPlanner

    self.csc = CurveSpeedController(self)
    self.slc = SpeedLimitController(self)
    self.equinox_atc = EquinoxAtc()  # Equinox custom: 0.8.14 AutoTurnControl slowdown and prompts
    self.equinox_speed = EquinoxSpeedLimiter()  # Equinox custom: 0.8.14 camera / section / bump slowdown
    self.equinox_curve_exit = EquinoxCurveExit()  # Equinox custom: less dull out of a curve

    self.csc_active = False
    self.csc_controlling_speed = False
    self.forcing_stop = False
    self.override_force_stop = False
    self.taco_controlling_speed = False

    self.force_stop_timer = 0
    self.stop_distance = 0

  def update(self, long_control_active, now, time_validated, v_cruise, v_ego, sm, frogpilot_toggles):
    self.update_force_stop(long_control_active, v_ego, sm, frogpilot_toggles)

    v_cruise_cluster = max(sm["carState"].vCruiseCluster * CV.KPH_TO_MS, v_cruise)

    v_ego_cluster = max(sm["carState"].vEgoCluster, v_ego)
    v_ego_diff = v_ego_cluster - v_ego

    # FrogsGoMoo's Curve Speed Controller
    self.csc.profile_learner.update(long_control_active, sm)

    if long_control_active and frogpilot_toggles.curve_speed_controller:
      self.csc_target = self.csc.update_target(v_cruise, v_ego)
    else:
      self.csc.target = None

      self.csc_target = v_cruise

    self.csc_active = self.csc_target < v_cruise

    # Pfeiferj's Speed Limit Controller
    if frogpilot_toggles.speed_limit_controller:
      self.slc.update_limits(self.frogpilot_planner.gps_position, now, time_validated, v_ego, sm)
      self.slc.update_override(v_cruise_cluster, v_ego_cluster, sm)

      self.slc_offset = self.slc.offset
      self.slc_target = self.slc.target
    elif frogpilot_toggles.show_speed_limits:
      self.slc.update_limits(self.frogpilot_planner.gps_position, now, time_validated, v_ego, sm)

      self.slc_offset = 0
      self.slc_target = self.slc.target
    else:
      self.slc.reset()

      self.slc_offset = 0
      self.slc_target = 0

    # Equinox custom: while TmapNDA is linked and "Speed Camera Slowdown" is on, its camera, section
    # and bump caps stand in for the speed limit controller's target (the owner's choice, P2).
    now_mono = time.monotonic()
    equinox_nda_linked = (getattr(frogpilot_toggles, "equinox_camera", False) and navi_fresh(sm, now_mono) and
                          sm["equinoxNavi"].active > 0)

    targets = [self.csc_target, v_cruise]
    if frogpilot_toggles.speed_limit_controller and self.slc_target > 0 and not equinox_nda_linked:
      targets.append(max(max(self.slc.overridden_speed, self.slc_target + self.slc_offset) - v_ego_diff, frogpilot_variables.CRUISING_SPEED))

    taco_target = v_cruise
    if long_control_active and frogpilot_toggles.taco_tune and not frogpilot_toggles.curve_speed_controller:
      turn_speeds = np.maximum(frogpilot_utilities.calculate_taco_turn_speeds(sm["modelV2"].orientationRate.z, sm["modelV2"].velocity.x, v_ego), 0.0)
      turn_distances = np.maximum(np.asarray(sm["modelV2"].position.x) - v_ego * frogpilot_variables.TACO_LAG_TIME, 0.0)
      taco_target = np.sqrt(turn_speeds ** 2 - 2 * CRUISE_MIN_ACCEL * turn_distances).min()
      targets.append(taco_target)

    taco_active = taco_target < v_cruise

    # Equinox custom: the 0.8.14 TmapNDA slowdowns as one cruise target, the lowest cap winning as in
    # road_speed_limiter.get_max_speed: AutoTurnControl (EquinoxAtc 2, 3) before a turn, fork, U-turn
    # or arrival, and speed cameras, section enforcement and speed bumps (EquinoxCamera). Off or a
    # stale equinoxNavi adds nothing.
    self.equinox_atc.update(sm, now_mono, v_ego, v_ego_diff, long_control_active, frogpilot_toggles)
    atc = self.equinox_atc
    navi = sm["equinoxNavi"]
    self.equinox_speed.update(sm, now_mono, v_ego, v_ego_diff, frogpilot_toggles, atc.cap_kph,
                              float(navi.atcTargetSpeed) if atc.cap_kph > 0 else 0., float(navi.atcTargetDist) if atc.cap_kph > 0 else 0.,
                              getattr(self.frogpilot_planner, "equinox_coast", None))
    atc.finish_slowdown(self.equinox_speed.atc_applied)
    if self.equinox_speed.target is not None:
      targets.append(self.equinox_speed.target)

    v_cruise = min(targets)

    self.csc_controlling_speed = self.csc_active and self.csc_target == v_cruise
    self.taco_controlling_speed = taco_active and taco_target == v_cruise

    # Equinox custom: out of a curve the planner sees more of the gap to the curve speed (equinox_corner.EquinoxCurveExit)
    if frogpilot_toggles.equinox_pedal:
      if self.csc_controlling_speed:
        curvature, time_to_point = frogpilot_utilities.model_road_curvature(sm["modelV2"], v_ego)
        opens = self.equinox_curve_exit.opens(curvature, time_to_point, v_ego, sm["controlsState"].desiredCurvature)
        v_cruise = self.equinox_curve_exit.update(DT_MDL, opens, v_cruise, v_ego, sm["carState"].aEgo, min(targets[1:]))
      else:
        self.equinox_curve_exit.blend = 0.

    return v_cruise

  def update_force_stop(self, long_control_active, v_ego, sm, frogpilot_toggles):
    if not sm["selfdriveState"].enabled or sm["frogpilotCarState"].pauseLongitudinal or sm["frogpilotCarState"].trafficModeEnabled or not frogpilot_toggles.force_stops:
      self.forcing_stop = False
      self.override_force_stop = False

      self.force_stop_timer = 0
      self.stop_distance = 0
      return

    stop_detected = self.frogpilot_planner.frogpilot_cem.stop_light_filter.x >= frogpilot_variables.THRESHOLD and self.frogpilot_planner.model_stopped
    stop_detected &= not self.frogpilot_planner.lead_relevant

    override_pressed = sm["carState"].gasPressed or self.frogpilot_planner.accel_pressed
    if override_pressed or not long_control_active:
      self.override_force_stop |= override_pressed and (self.forcing_stop or stop_detected)

      self.forcing_stop = False

      self.force_stop_timer = 0
      self.stop_distance = 0
      return

    if self.override_force_stop:
      if not sm["carState"].standstill and not self.frogpilot_planner.frogpilot_cem.stop_light_signal:
        self.override_force_stop = self.frogpilot_planner.frogpilot_cem.stop_light_filter.x >= frogpilot_variables.THRESHOLD
      return

    if self.forcing_stop or stop_detected:
      model_stop_distance = next((distance for distance, velocity in zip(sm["modelV2"].position.x, sm["modelV2"].velocity.x) if velocity < 0.05), None)

    if self.forcing_stop:
      self.stop_distance = max(self.stop_distance - v_ego * DT_MDL, 0)

      if model_stop_distance is not None:
        self.stop_distance = model_stop_distance
      return

    if stop_detected and not sm["carState"].standstill:
      self.force_stop_timer += DT_MDL

      if self.force_stop_timer >= 0.5:
        self.forcing_stop = True

        self.force_stop_timer = 0
        self.stop_distance = model_stop_distance
        if model_stop_distance is None:
          self.stop_distance = min(zip(sm["modelV2"].velocity.x, sm["modelV2"].position.x, strict=True))[1]
    else:
      self.force_stop_timer = 0
