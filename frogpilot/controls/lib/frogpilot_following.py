#!/usr/bin/env python3
import os

import numpy as np

from cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import COMFORT_BRAKE, STOP_DISTANCE, desired_follow_distance

from openpilot.frogpilot.common import frogpilot_utilities, frogpilot_variables
from openpilot.frogpilot.controls.lib.equinox_catch_up import OpeningLeadSmoothing
from openpilot.frogpilot.controls.lib.equinox_follow_gap import PARAM_KEY as EQUINOX_FOLLOW_PARAM, EquinoxFollowGap
from openpilot.frogpilot.controls.lib.equinox_launch import EquinoxLaunch, launch_tr, model_lead_accel, model_lead_prob, model_plan_speed
from openpilot.selfdrive.modeld.constants import ModelConstants

TRAFFIC_ACCELERATION_JERK = 0.5
TRAFFIC_DANGER_JERK = 1.0
TRAFFIC_FOLLOW = 1.0
TRAFFIC_SPEED_JERK = 0.5

class FrogPilotFollowing:
  def __init__(self, FrogPilotPlanner):
    self.frogpilot_planner = FrogPilotPlanner

    self.following_lead = False

    self.acceleration_jerk = 0
    self.base_t_follow = 0
    self.danger_jerk = 0
    self.desired_follow_distance = 0
    self.speed_jerk = 0
    self.t_follow = 0

    # Equinox custom: the 0.8.14 following gap (speed band + learned gap scale) for the comma-pedal Equinox
    params = Params()
    # Bench mode (tools/equinox_bench, EQUINOX_BENCH=1) learns the virtual car, so it keeps that in memory only
    equinox_bench = os.getenv("EQUINOX_BENCH") == "1"
    self.equinox_follow = EquinoxFollowGap(params.get(EQUINOX_FOLLOW_PARAM),
                                           None if equinox_bench else params.put_nonblocking, log=not equinox_bench)
    self.equinox_follow_active = False

    # Equinox custom: the 0.8.14 launch assist (lead-launch TR blend + stop accel boost)
    self.equinox_launch = EquinoxLaunch()
    self.equinox_launch_active = False

    # Equinox custom: a quicker plan while the lead pulls away
    self.equinox_opening_lead = OpeningLeadSmoothing()

  def update(self, long_control_active, v_ego, sm, frogpilot_toggles):
    self.equinox_follow_active = False
    self.equinox_launch_active = False
    personality = sm["selfdriveState"].personality
    traffic_mode = sm["frogpilotCarState"].trafficModeEnabled
    # Equinox custom: AI sits on top of the personality like Traffic does; its smoothness is Standard's
    ai_mode = frogpilot_toggles.equinox_ai_gap_mode if frogpilot_toggles.equinox_pedal else 0
    ai_selected = ai_mode >= 2 and sm["frogpilotCarState"].equinoxAiGap and not traffic_mode
    if ai_selected:
      personality = log.LongitudinalPersonality.standard
    if traffic_mode:
      self.acceleration_jerk = TRAFFIC_ACCELERATION_JERK
      self.danger_jerk = TRAFFIC_DANGER_JERK
      self.speed_jerk = TRAFFIC_SPEED_JERK

      self.t_follow = TRAFFIC_FOLLOW
    else:
      if personality == log.LongitudinalPersonality.aggressive:
        if sm["carState"].aEgo >= 0:
          self.acceleration_jerk = frogpilot_toggles.aggressive_jerk_acceleration
          self.speed_jerk = frogpilot_toggles.aggressive_jerk_speed
        else:
          self.acceleration_jerk = frogpilot_toggles.aggressive_jerk_deceleration
          self.speed_jerk = frogpilot_toggles.aggressive_jerk_speed_decrease

        self.danger_jerk = frogpilot_toggles.aggressive_jerk_danger
        self.t_follow = frogpilot_toggles.aggressive_follow
      elif personality == log.LongitudinalPersonality.standard:
        if sm["carState"].aEgo >= 0:
          self.acceleration_jerk = frogpilot_toggles.standard_jerk_acceleration
          self.speed_jerk = frogpilot_toggles.standard_jerk_speed
        else:
          self.acceleration_jerk = frogpilot_toggles.standard_jerk_deceleration
          self.speed_jerk = frogpilot_toggles.standard_jerk_speed_decrease

        self.danger_jerk = frogpilot_toggles.standard_jerk_danger
        self.t_follow = frogpilot_toggles.standard_follow
      elif personality == log.LongitudinalPersonality.relaxed:
        if sm["carState"].aEgo >= 0:
          self.acceleration_jerk = frogpilot_toggles.relaxed_jerk_acceleration
          self.speed_jerk = frogpilot_toggles.relaxed_jerk_speed
        else:
          self.acceleration_jerk = frogpilot_toggles.relaxed_jerk_deceleration
          self.speed_jerk = frogpilot_toggles.relaxed_jerk_speed_decrease

        self.danger_jerk = frogpilot_toggles.relaxed_jerk_danger
        self.t_follow = frogpilot_toggles.relaxed_follow

    # Equinox custom: every profile, Traffic included, has its own band and keeps the launch assist
    self.equinox_follow_active = frogpilot_toggles.equinox_pedal
    if self.equinox_follow_active:
      lead = self.frogpilot_planner.lead_one
      long_plan = sm["longitudinalPlan"]
      plan_ok = sm.alive["longitudinalPlan"] and sm.valid["longitudinalPlan"]
      self.t_follow = self.equinox_follow.update(
        DT_MDL, v_ego, personality, lead.status, lead.dRel, lead.vLead, lead.aLeadK,
        sm["carControl"].longActive, sm["carState"].gasPressed, sm["carState"].brakePressed,
        sm["carControl"].actuators.accel, self.frogpilot_planner.lateral_acceleration,
        sm["modelV2"].meta.laneChangeState != log.LaneChangeState.off, traffic_mode, ai_mode, ai_selected,
        long_plan.aTarget if plan_ok else None, plan_ok and str(long_plan.longitudinalPlanSource).startswith("lead"))
      self.t_follow = launch_tr(self.t_follow, self.update_equinox_launch(v_ego, sm, frogpilot_toggles))

    self.following_lead = self.frogpilot_planner.lead_one.status
    self.following_lead &= self.frogpilot_planner.lead_one.dRel < (self.t_follow * 2) * v_ego

    if self.frogpilot_planner.frogpilot_weather.weather_id != 0:
      self.t_follow = min(self.t_follow + self.frogpilot_planner.frogpilot_weather.increase_following_distance, frogpilot_variables.MAX_T_FOLLOW)

    self.base_t_follow = self.t_follow

    if self.equinox_follow_active:
      self.update_equinox_opening_lead(long_control_active, v_ego, sm)

    if long_control_active and self.frogpilot_planner.lead_one.status:
      older_model = not frogpilot_utilities.predicts_lead_trajectories(frogpilot_toggles.model_path)
      if older_model and not self.equinox_follow_active and not sm["frogpilotCarState"].trafficModeEnabled and frogpilot_toggles.has_radar and frogpilot_toggles.human_following:
        self.update_follow_values(self.frogpilot_planner.lead_one.dRel, v_ego, self.frogpilot_planner.lead_one.vLead)

      self.desired_follow_distance = desired_follow_distance(v_ego, self.frogpilot_planner.lead_one.vLead, self.t_follow)
    else:
      self.desired_follow_distance = 0

  def update_follow_values(self, lead_distance, v_ego, v_lead):
    # Offset by FrogAi for FrogPilot for a more natural approach to a faster lead
    if v_lead > v_ego:
      distance_factor = max(lead_distance - (v_ego * self.t_follow), 1)
      accelerating_offset = float(np.clip(STOP_DISTANCE - v_ego, 1, distance_factor))

      self.acceleration_jerk /= accelerating_offset
      self.speed_jerk /= accelerating_offset
      self.t_follow /= accelerating_offset

    # Offset by FrogAi for FrogPilot for a more natural approach to a slower lead
    if v_lead < v_ego:
      distance_factor = max(lead_distance - (v_lead * self.t_follow), 1)
      braking_offset = float(np.clip(min(v_ego - v_lead, v_lead) - COMFORT_BRAKE, 1, distance_factor))

      if lead_distance >= 100:
        far_lead_offset = max(lead_distance - (v_ego * self.t_follow) - STOP_DISTANCE, 0)
        braking_offset += far_lead_offset

      self.t_follow /= braking_offset

  def update_equinox_opening_lead(self, long_control_active, v_ego, sm):
    """Equinox custom: ease the planner's accel-change and jerk costs while the lead pulls away."""
    lead = self.frogpilot_planner.lead_one
    gap_over_target = lead_speed_change = 0.
    active = bool(long_control_active and lead.status and sm.valid["modelV2"] and len(sm["modelV2"].leadsV3))
    if active:
      gap_over_target = (lead.dRel - desired_follow_distance(v_ego, lead.vLead, self.t_follow)) / max(v_ego, 1.)
      model_speeds = sm["modelV2"].leadsV3[0].v
      lead_speed_change = model_speeds[1] - model_speeds[0] if len(model_speeds) > 1 else 0.
    scale = self.equinox_opening_lead.update(DT_MDL, active, v_ego, lead.vLead, gap_over_target, lead_speed_change)
    self.acceleration_jerk *= scale
    self.speed_jerk *= scale

  def update_equinox_launch(self, v_ego, sm, frogpilot_toggles):
    """Equinox custom: run the 0.8.14 launch detector and boost latch; returns the TR blend."""
    planner = self.frogpilot_planner
    lead = planner.lead_one
    vcruise = planner.frogpilot_vcruise
    radar_errors = sm["radarState"].radarErrors
    long_plan = sm["longitudinalPlan"]
    car_state = sm["carState"]
    model_valid = sm.valid["modelV2"]
    # radard already took IncreasedStoppedDistance off dRel; the 0.8.14 launch rules want the real gap
    # (the planner publishes 0 for it in Traffic)
    increased_stop = 0
    if not sm["frogpilotCarState"].trafficModeEnabled:
      increased_stop = frogpilot_toggles.increase_stopped_distance
      if planner.frogpilot_weather.weather_id != 0:
        increased_stop += planner.frogpilot_weather.increase_stopped_distance
    blend = self.equinox_launch.update(
      DT_MDL, frogpilot_toggles.equinox_launch_boost,
      cruise_enabled=sm["carControl"].enabled,
      long_active=sm["carControl"].longActive,
      v_ego=v_ego, a_ego=sm["carState"].aEgo,
      gas_pressed=sm["carState"].gasPressed, brake_pressed=sm["carState"].brakePressed,
      lead_status=lead.status, lead_distance=lead.dRel + increased_stop, lead_v_lead=lead.vLead,
      model_lead_accel=model_lead_accel(sm["modelV2"]) if sm.valid["modelV2"] else 0.0,
      can_valid=sm["carState"].canValid,
      radar_valid=sm.valid["radarState"],
      radar_error=bool(radar_errors.canError or radar_errors.radarUnavailableTemporary),
      fcw=long_plan.fcw, plan_valid=sm.valid["longitudinalPlan"], plan_source=long_plan.longitudinalPlanSource,
      curve_active=vcruise.csc_controlling_speed, curve_target=getattr(vcruise, "csc_target", float("inf")),
      speed_limit_target=planner.v_cruise if planner.v_cruise > 0 else float("inf"),
      standstill_mode=frogpilot_toggles.equinox_standstill_launch,
      model_plan_speed=model_plan_speed(sm["modelV2"], ModelConstants.T_IDXS) if model_valid else float("nan"),
      lead_prob=model_lead_prob(sm["modelV2"]) if model_valid else 0.0,
      vetoes={
        "red_light": planner.frogpilot_cem.stop_light_detected,
        "forcing_stop": vcruise.forcing_stop,
        "model_stop": sm["modelV2"].action.shouldStop,
        "parking_brake": car_state.parkingBrake,
        "gear": car_state.gearShifter in frogpilot_variables.NON_DRIVING_GEARS,
        "main_paused": sm["frogpilotCarState"].pauseLongitudinal,
      })
    self.equinox_launch_active = self.equinox_launch.active
    return blend
