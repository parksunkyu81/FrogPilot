#!/usr/bin/env python3
import numpy as np

from cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import COMFORT_BRAKE, STOP_DISTANCE, desired_follow_distance

from openpilot.frogpilot.common import frogpilot_utilities, frogpilot_variables
from openpilot.frogpilot.controls.lib.equinox_follow_gap import PARAM_KEY as EQUINOX_FOLLOW_PARAM, EquinoxFollowGap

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
    self.equinox_follow = EquinoxFollowGap(params.get(EQUINOX_FOLLOW_PARAM), params.put_nonblocking)
    self.equinox_follow_active = False

  def update(self, long_control_active, v_ego, sm, frogpilot_toggles):
    self.equinox_follow_active = False
    if sm["frogpilotCarState"].trafficModeEnabled:
      self.acceleration_jerk = TRAFFIC_ACCELERATION_JERK
      self.danger_jerk = TRAFFIC_DANGER_JERK
      self.speed_jerk = TRAFFIC_SPEED_JERK

      self.t_follow = TRAFFIC_FOLLOW
    else:
      personality = sm["selfdriveState"].personality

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

      self.equinox_follow_active = frogpilot_toggles.equinox_pedal
      if self.equinox_follow_active:
        lead = self.frogpilot_planner.lead_one
        self.t_follow = self.equinox_follow.update(
          DT_MDL, v_ego, personality, lead.status, lead.dRel, lead.vLead, lead.aLeadK,
          sm["carControl"].longActive, sm["carState"].gasPressed, sm["carState"].brakePressed,
          sm["carControl"].actuators.accel, self.frogpilot_planner.lateral_acceleration,
          sm["modelV2"].meta.laneChangeState != log.LaneChangeState.off)

    self.following_lead = self.frogpilot_planner.lead_one.status
    self.following_lead &= self.frogpilot_planner.lead_one.dRel < (self.t_follow * 2) * v_ego

    if self.frogpilot_planner.frogpilot_weather.weather_id != 0:
      self.t_follow = min(self.t_follow + self.frogpilot_planner.frogpilot_weather.increase_following_distance, frogpilot_variables.MAX_T_FOLLOW)

    self.base_t_follow = self.t_follow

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
