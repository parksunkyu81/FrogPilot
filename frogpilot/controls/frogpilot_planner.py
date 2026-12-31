#!/usr/bin/env python3
import json
import os
import time

import cereal.messaging as messaging
from cereal import car
import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY, CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import A_CHANGE_COST, DANGER_ZONE_COST, J_EGO_COST, STOP_DISTANCE

from openpilot.frogpilot.common import frogpilot_utilities, frogpilot_variables
from openpilot.frogpilot.controls.lib import equinox_brake_places
from openpilot.frogpilot.controls.lib.conditional_experimental_mode import ConditionalExperimentalMode
from openpilot.frogpilot.controls.lib.equinox_coast_learner import PARAM_KEY as EQUINOX_COAST_PARAM, EquinoxCoastLearner
from openpilot.frogpilot.controls.lib.equinox_engine_brake import EquinoxEngineBrake
from openpilot.frogpilot.controls.lib.equinox_free_accel import EquinoxFreeAccel, STATE as FREE_ACCEL
from openpilot.frogpilot.controls.lib.equinox_pedal_level import LEVEL_IDS
from openpilot.frogpilot.controls.lib.equinox_soft_return import MODEL_T_S as SOFT_RETURN_T_S, EquinoxSoftReturn
from openpilot.frogpilot.controls.lib.equinox_stop_coast import EquinoxStopCoastShadow
from openpilot.frogpilot.controls.lib.frogpilot_acceleration import FrogPilotAcceleration
from openpilot.frogpilot.controls.lib.frogpilot_events import FrogPilotEvents
from openpilot.frogpilot.controls.lib.frogpilot_following import FrogPilotFollowing
from openpilot.frogpilot.controls.lib.frogpilot_vcruise import FrogPilotVCruise
from openpilot.frogpilot.controls.lib.speed_limit_filler import SpeedLimitFiller
from openpilot.frogpilot.controls.lib.weather_checker import WeatherChecker

class FrogPilotPlanner:
  def __init__(self, ThemeManager, frogpilot_api):
    self.params = Params(return_defaults=True)

    self.frogpilot_acceleration = FrogPilotAcceleration(self)
    self.frogpilot_cem = ConditionalExperimentalMode(self)
    self.frogpilot_events = FrogPilotEvents(self, ThemeManager)
    self.frogpilot_following = FrogPilotFollowing(self)
    self.frogpilot_vcruise = FrogPilotVCruise(self)
    self.frogpilot_weather = WeatherChecker(frogpilot_api)
    self.speed_limit_filler = SpeedLimitFiller()

    self.accel_pressed = False
    self.curve_ahead = False
    self.decel_pressed = False
    self.driving_in_curve = False
    self.experimental_mode_pressed = False
    self.gps_valid = False
    self.lateral_check = False
    self.lead_relevant = False
    self.model_stopped = False
    self.speed_limit_accepted = False

    self.accel_press_count = 0
    self.decel_press_count = 0
    self.experimental_mode_press_count = None
    self.lane_width_left = 0
    self.lane_width_right = 0
    self.lateral_acceleration = 0
    self.model_length = 0
    self.next_gps_position_save = 0
    self.peak_lateral_acceleration = 0
    self.road_curvature = 0
    self.road_curvature_peak = 0
    self.roll_compensation = 0
    self.time_to_curve = 0
    self.v_cruise = 0

    last_gps_position = json.loads(self.params.get("LastGPSPosition") or "{}")
    self.gps_bearing = last_gps_position.get("bearing", 0.)
    self.gps_position = None
    self.last_gps_position = None

    self.gps_location_service = get_gps_location_service(self.params)

    self.ui_event_sock = messaging.sub_sock("frogpilotUIEvent")

    self.lane_width_filter = FirstOrderFilter(np.zeros(2), 0.15, DT_MDL)
    self.road_edge_filter = FirstOrderFilter(np.zeros(2), 0.15, DT_MDL)

    # Equinox custom: the 0.8.14 coast decel learner, for the 자동 (Auto) turn and camera slopes
    # Bench mode (tools/equinox_bench, EQUINOX_BENCH=1) learns the virtual car, so it keeps that in memory only
    equinox_bench = os.getenv("EQUINOX_BENCH") == "1"
    self.equinox_coast = EquinoxCoastLearner(self.params.get(EQUINOX_COAST_PARAM),
                                             None if equinox_bench else self.params.put_nonblocking, log=not equinox_bench)
    # Equinox custom: stop coasting, log only (docs/equinox/stop_coast_design.md). Never reaches the plan or the pedal
    self.equinox_stop_coast = EquinoxStopCoastShadow(log=not equinox_bench)
    # Equinox custom: engine braking with the pedal eased (docs/equinox/engine_brake_activation_design.md)
    try:
      self.equinox_engine_brake = EquinoxEngineBrake(log=not equinox_bench)
    except Exception:
      cloudlog.exception("equinox_engine_brake: not loaded")
      self.equinox_engine_brake = None
    # Equinox custom: no strong pull right after a brake release (docs/equinox/soft_return_design.md)
    self.equinox_soft_return = EquinoxSoftReturn()
    # ... and less acceleration on a free road while a brake is likely, with the same setting
    try:
      self.equinox_free_accel = EquinoxFreeAccel()
    except Exception:
      cloudlog.exception("equinox_free_accel: not loaded")
      self.equinox_free_accel = None
    # Equinox custom: where the driver braked on the drives before, a cue for it (docs/equinox/brake_places_design.md). The bench keeps nothing
    self.equinox_brake_places = None if equinox_bench or self.equinox_engine_brake is None else equinox_brake_places.BrakePlaces().start()

  @property
  def equinox_pedal_eased(self):
    # Equinox custom: engine braking really holds the pedal down, or did a moment ago, or the speed is held after a brake release.
    # The learners skip the driver's gas then
    now = time.monotonic()
    return ((self.equinox_engine_brake is not None and self.equinox_engine_brake.eased_recently(now)) or
            (self.equinox_soft_return is not None and self.equinox_soft_return.eased_recently(now)) or
            (self.equinox_free_accel is not None and self.equinox_free_accel.eased_recently(now)))

  def update_equinox_soft_return(self, long_control_active, v_ego, sm):
    car_state, model_v, lead = sm["carState"], sm["modelV2"].velocity, sm["radarState"].leadOne
    fresh = all(sm.alive[s] and sm.valid[s] for s in ("carState", "carControl", "radarState"))
    known = len(model_v.t) > 0 and len(model_v.t) == len(model_v.x)
    self.frogpilot_acceleration.max_accel = self.equinox_soft_return.update(
      time.monotonic(), DT_MDL, long_control_active and fresh, v_ego, car_state.brakePressed, car_state.gasPressed,
      lead.dRel if lead.status else 0., float(np.interp(SOFT_RETURN_T_S, model_v.t, model_v.x)) if known else None,
      sm["longitudinalPlan"].aTarget, self.frogpilot_acceleration.max_accel)

  def update_equinox_free_accel(self, long_control_active, v_ego, sm):
    car_state, lead = sm["carState"], sm["radarState"].leadOne
    fresh = all(sm.alive[s] and sm.valid[s] for s in ("carState", "carControl", "radarState"))
    # the inputs are those of the frame before: engine braking comes later in update(), 0.05 s make no difference here
    self.frogpilot_acceleration.max_accel = self.equinox_free_accel.update(
      time.monotonic(), DT_MDL, long_control_active and fresh, v_ego, car_state.brakePressed, car_state.gasPressed,
      lead.dRel if lead.status else 0., self.equinox_engine_brake.inputs if self.equinox_engine_brake is not None else None,
      sm["longitudinalPlan"].aTarget, self.frogpilot_acceleration.max_accel)

  def update_equinox_brake_places(self, v_ego, sm, frogpilot_toggles):
    car_state, engine_brake = sm["carState"], self.equinox_engine_brake
    self.equinox_brake_places.update(time.monotonic(), time.time(), frogpilot_toggles.equinox_brake_places, v_ego, car_state.brakePressed,
                                     car_state.gasPressed, equinox_brake_places.read_gps(sm, self.gps_location_service), cue=engine_brake.place_cue,
                                     eased=engine_brake.place_leads and sm["frogpilotCarState"].equinoxEbHolding, prob=engine_brake.prob,
                                     ready=engine_brake.place_open)

  def update_equinox_engine_brake(self, long_control_active, v_ego, sm, frogpilot_toggles):
    car_state, model, radar = sm["carState"], sm["modelV2"], sm["radarState"]
    predictions, orientation, leads = model.meta.disengagePredictions, sm["carControl"].orientationNED, model.leadsV3
    # modelV2 paces this process; the others must not be left over from a stalled process
    fresh = all(sm.alive[s] and sm.valid[s] for s in ("carState", "carControl", "radarState")) and sm.alive["longitudinalPlan"]
    leads_v3 = None
    if len(leads) > 1 and len(leads[0].v) > 2 and len(leads[0].a) > 0:
      leads_v3 = (leads[0].prob, leads[0].v[0], leads[0].a[0], leads[0].v[1], leads[0].v[2])
    lead_one, lead_two = ((lead.status, lead.dRel, lead.vRel, lead.aLeadK) for lead in (radar.leadOne, radar.leadTwo))
    self.equinox_engine_brake.update(
      time.monotonic(), DT_MDL, frogpilot_toggles.equinox_engine_brake,
      long_control_active and fresh and car_state.gearShifter == car.CarState.GearShifter.drive,
      v_ego, car_state.aEgo, car_state.gasPressed, car_state.brakePressed, orientation[1] if len(orientation) == 3 else None,
      sm["longitudinalPlan"].aTarget, lead_one, lead_two, leads_v3, list(model.velocity.t), list(model.velocity.x),
      model.action.desiredAcceleration, list(predictions.brakeDisengageProbs), list(predictions.gasDisengageProbs),
      list(predictions.brake3MetersPerSecondSquaredProbs), sm["carOutput"].actuatorsOutput.gas, self.equinox_coast.coast_decel,
      held=sm["frogpilotCarState"].equinoxEbHolding, place=self.equinox_brake_places.strength if self.equinox_brake_places is not None else 0.,
      use_place=frogpilot_toggles.equinox_brake_places == equinox_brake_places.ON)

  def update(self, now, time_validated, sm, frogpilot_toggles):
    self.accel_pressed = sm["frogpilotCarState"].accelPressCount > self.accel_press_count
    self.decel_pressed = sm["frogpilotCarState"].decelPressCount > self.decel_press_count

    if self.experimental_mode_press_count is not None:
      self.experimental_mode_pressed = sm["frogpilotCarState"].experimentalModePressCount > self.experimental_mode_press_count

    self.accel_press_count = sm["frogpilotCarState"].accelPressCount
    self.decel_press_count = sm["frogpilotCarState"].decelPressCount
    self.experimental_mode_press_count = sm["frogpilotCarState"].experimentalModePressCount

    self.speed_limit_accepted = False
    for msg in messaging.drain_sock(self.ui_event_sock):
      ui_event = msg.frogpilotUIEvent
      if ui_event.which() == "experimentalModePressed":
        self.experimental_mode_pressed = True
      elif ui_event.which() == "screenRecorderEvent":
        self.frogpilot_events.screen_recorder_events.append(ui_event.screenRecorderEvent.raw)
      elif ui_event.which() == "speedLimitAccepted":
        self.speed_limit_accepted = True

    self.lead_one = sm["radarState"].leadOne

    long_control_active = sm["carControl"].longActive

    v_cruise = min(sm["carState"].vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS
    v_ego = max(sm["carState"].vEgo, 0)

    self.model_length = sm["modelV2"].position.x[-1]

    self.lead_relevant = self.is_lead_relevant(self.lead_one, sm["carState"].standstill, v_ego)

    self.frogpilot_acceleration.update(v_ego, sm, frogpilot_toggles)

    # Equinox custom: only lowers the acceleration ceiling just set. A failure ends it for the drive and leaves that ceiling
    if frogpilot_toggles.equinox_soft_return and self.equinox_soft_return is not None:
      try:
        self.update_equinox_soft_return(long_control_active, v_ego, sm)
      except Exception:
        cloudlog.exception("equinox_soft_return: disabled")
        self.equinox_soft_return = None
    if frogpilot_toggles.equinox_soft_return and self.equinox_free_accel is not None:
      try:
        self.update_equinox_free_accel(long_control_active, v_ego, sm)
      except Exception:
        cloudlog.exception("equinox_free_accel: disabled")
        self.equinox_free_accel = None

    self.frogpilot_vcruise.slc.frogpilot_toggles = frogpilot_toggles

    self.frogpilot_cem.update(v_ego, sm, frogpilot_toggles)

    self.driving_in_curve = abs(self.lateral_acceleration) >= frogpilot_variables.MINIMUM_LATERAL_ACCELERATION

    self.frogpilot_events.update(long_control_active, sm, frogpilot_toggles)

    self.frogpilot_following.update(long_control_active, v_ego, sm, frogpilot_toggles)

    # Equinox custom: learn how hard the car coasts with the comma pedal at zero (0.8.14 follow_learner).
    # The pedal command is what card sent (carOutput); without it nothing is learned. Lateral accel from
    # the measured curvature: carState.yawRate reads 0 for whole segments on this car.
    # orientationNED is empty until the pose is calibrated: no grade, nothing learned.
    orientation = sm["carControl"].orientationNED
    if frogpilot_toggles.equinox_pedal and sm.alive["carOutput"] and sm.valid["carOutput"] and len(orientation) == 3:
      self.equinox_coast.update(time.monotonic(), DT_MDL, v_ego, sm["carState"].aEgo, sm["carOutput"].actuatorsOutput.gas,
                                sm["carState"].gasPressed, sm["carState"].brakePressed, long_control_active,
                                v_ego ** 2 * sm["controlsState"].curvature, orientation[1])

    # Equinox custom: stop coasting shadow -- where it would hold / lift before a stop, logged per approach.
    # A failure here only turns the shadow off for the drive; it never touches the plan.
    if frogpilot_toggles.equinox_pedal and frogpilot_toggles.equinox_stop_coast >= 1 and self.equinox_stop_coast is not None:
      try:
        lead, model = sm["radarState"].leadOne, sm["modelV2"]
        pedal_cmd = sm["carOutput"].actuatorsOutput.gas if sm.alive["carOutput"] else 1.
        self.equinox_stop_coast.update(time.monotonic(), DT_MDL, v_ego, long_control_active, sm["carState"].gasPressed,
                                       sm["carState"].brakePressed, pedal_cmd, lead.status, lead.modelProb, lead.dRel, lead.vLead,
                                       lead.aLeadK, model.velocity.t, model.velocity.x, model.position.x, self.equinox_coast.coast_decel)
      except Exception:
        cloudlog.exception("equinox_stop_coast: shadow disabled")
        self.equinox_stop_coast = None

    # Equinox custom: the places the driver brakes at. A failure ends them for the drive and nothing else
    if frogpilot_toggles.equinox_pedal and self.equinox_brake_places is not None and self.equinox_engine_brake is not None:
      try:
        self.update_equinox_brake_places(v_ego, sm, frogpilot_toggles)
      except Exception:
        cloudlog.exception("equinox_brake_places: disabled")
        self.equinox_brake_places = None

    # Equinox custom: engine braking. A failure turns it off for the drive (no pedal ceiling)
    if frogpilot_toggles.equinox_pedal and self.equinox_engine_brake is not None:
      try:
        self.update_equinox_engine_brake(long_control_active, v_ego, sm, frogpilot_toggles)
      except Exception:
        cloudlog.exception("equinox_engine_brake: disabled")
        self.equinox_engine_brake = None

    gps_location = sm[self.gps_location_service]
    self.gps_valid = frogpilot_utilities.is_gps_location_valid(self.gps_location_service, sm)
    if self.gps_valid:
      self.gps_bearing = gps_location.bearingDeg
      self.gps_position = {
        "latitude": gps_location.latitude,
        "longitude": gps_location.longitude,
        "bearing": gps_location.bearingDeg,
      }
      self.last_gps_position = self.gps_position

      if time.monotonic() >= self.next_gps_position_save:
        self.params.put_nonblocking("LastGPSPosition", json.dumps(self.gps_position))
        self.next_gps_position_save = time.monotonic() + frogpilot_variables.GPS_POSITION_SAVE_INTERVAL
    else:
      self.gps_position = None

    if frogpilot_toggles.speed_limit_filler:
      self.speed_limit_filler.update(self.gps_position, v_ego, sm, frogpilot_toggles)

    if v_ego >= frogpilot_toggles.minimum_lane_change_speed:
      lane_widths, road_edge_distances = frogpilot_utilities.calculate_lane_widths(sm["modelV2"])
      self.lane_width_filter.update(lane_widths)
      self.road_edge_filter.update(road_edge_distances)

      self.lane_width_left, self.lane_width_right = np.where(self.road_edge_filter.x >= self.lane_width_filter.x, self.lane_width_filter.x, 0).tolist()
    else:
      self.lane_width_left = 0
      self.lane_width_right = 0

    self.lateral_acceleration = v_ego**2 * sm["controlsState"].curvature if sm.all_checks(service_list=["carState", "controlsState"]) else 0

    self.lateral_check = v_ego >= frogpilot_toggles.pause_lateral_below_speed
    self.lateral_check |= not (sm["carState"].leftBlinker or sm["carState"].rightBlinker) and frogpilot_toggles.pause_lateral_below_signal
    self.lateral_check |= sm["carState"].standstill
    self.lateral_check &= not sm["frogpilotCarState"].pauseLateral

    self.model_stopped = self.model_length < frogpilot_variables.CRUISING_SPEED * frogpilot_variables.PLANNER_TIME

    self.roll_compensation = sm["liveParameters"].roll * ACCELERATION_DUE_TO_GRAVITY

    self.frogpilot_vcruise.csc.update_max_limit(sm, frogpilot_toggles)
    self.frogpilot_vcruise.csc.update_lateral_acceleration(frogpilot_toggles)

    self.road_curvature, self.time_to_curve, self.road_curvature_peak = frogpilot_utilities.calculate_road_curvature(
      sm["modelV2"], v_ego, self.frogpilot_vcruise.csc.lateral_acceleration, self.roll_compensation,
      frogpilot_toggles.equinox_pedal
    )
    self.peak_lateral_acceleration = v_ego**2 * self.road_curvature_peak

    if self.curve_ahead or self.frogpilot_cem.curve_detected:
      self.curve_ahead = self.peak_lateral_acceleration > frogpilot_variables.CURVE_AHEAD_EXIT
    else:
      self.curve_ahead = self.peak_lateral_acceleration > frogpilot_variables.CURVE_AHEAD_ENTER and self.time_to_curve > 1
    self.curve_ahead &= v_ego > frogpilot_variables.CRUISING_SPEED
    self.curve_ahead &= not (sm["carState"].leftBlinker or sm["carState"].rightBlinker)

    self.v_cruise = self.frogpilot_vcruise.update(long_control_active, now, time_validated, v_cruise, v_ego, sm, frogpilot_toggles)
    # Equinox custom: the 0.8.14 AutoTurnControl alerts, raised on the frame their texts go out
    # in frogpilotPlan (selfdrived's alert callbacks read them from there).
    self.frogpilot_vcruise.equinox_atc.add_events(self.frogpilot_events.events)

    if self.gps_valid and time_validated and frogpilot_toggles.weather_presets:
      self.frogpilot_weather.update_weather(self.gps_position, now, frogpilot_toggles)
    else:
      self.frogpilot_weather.weather_id = 0

  def is_lead_relevant(self, lead, standstill, v_ego):
    following_speed = max(v_ego, frogpilot_variables.CRUISING_SPEED)
    lead_speed = lead.vLead + min(lead.aLeadK, 0) * frogpilot_variables.PLANNER_TIME / 2

    relevant_lead = lead.status
    relevant_lead &= lead.dRel < (0 if standstill else self.model_length) + STOP_DISTANCE + frogpilot_variables.LEAD_STOP_MARGIN
    relevant_lead &= lead.dRel < STOP_DISTANCE + following_speed * frogpilot_variables.MAX_T_FOLLOW + max(following_speed - lead_speed, 0) * frogpilot_variables.PLANNER_TIME
    return relevant_lead

  def publish(self, theme_update_count, sm, pm, frogpilot_toggles):
    frogpilot_plan_send = messaging.new_message("frogpilotPlan")
    frogpilot_plan_send.valid = sm.all_checks(service_list=["carState", "controlsState", "selfdriveState", "radarState"])
    frogpilotPlan = frogpilot_plan_send.frogpilotPlan

    frogpilotPlan.accelerationJerk = float(A_CHANGE_COST * self.frogpilot_following.acceleration_jerk)
    frogpilotPlan.dangerJerk = float(DANGER_ZONE_COST * self.frogpilot_following.danger_jerk)
    frogpilotPlan.speedJerk = float(J_EGO_COST * self.frogpilot_following.speed_jerk)

    frogpilotPlan.ceStatus = self.frogpilot_cem.status_value

    frogpilotPlan.cscActive = self.frogpilot_vcruise.csc_active
    self.frogpilot_vcruise.equinox_atc.fill(frogpilotPlan)  # Equinox custom
    self.frogpilot_vcruise.equinox_speed.fill(frogpilotPlan)  # Equinox custom
    frogpilotPlan.cscControllingSpeed = self.frogpilot_vcruise.csc_controlling_speed
    frogpilotPlan.cscLateralAcceleration = float(self.frogpilot_vcruise.csc.lateral_acceleration)
    frogpilotPlan.cscSpeed = float(self.frogpilot_vcruise.csc_target)
    frogpilotPlan.cscTraining = self.frogpilot_vcruise.csc.enable_training

    frogpilotPlan.desiredFollowDistance = int(self.frogpilot_following.desired_follow_distance)

    frogpilotPlan.experimentalMode = self.frogpilot_cem.experimental_mode or self.frogpilot_vcruise.slc.experimental_mode
    frogpilotPlan.experimentalMode &= not frogpilot_toggles.conditional_experimental_mode or self.frogpilot_cem.status_value != frogpilot_variables.CE_STATUS["USER_DISABLED"]

    frogpilotPlan.forcingStop = self.frogpilot_vcruise.forcing_stop
    frogpilotPlan.forcingStopLength = self.frogpilot_vcruise.stop_distance

    frogpilotPlan.frogpilotEvents = self.frogpilot_events.events.to_msg()

    frogpilotPlan.gpsBearing = self.gps_bearing

    if sm["frogpilotCarState"].trafficModeEnabled:
      frogpilotPlan.increasedStoppedDistance = 0
    else:
      frogpilotPlan.increasedStoppedDistance = frogpilot_toggles.increase_stopped_distance
      if self.frogpilot_weather.weather_id != 0:
        frogpilotPlan.increasedStoppedDistance += self.frogpilot_weather.increase_stopped_distance

    frogpilotPlan.laneWidthLeft = self.lane_width_left
    frogpilotPlan.laneWidthRight = self.lane_width_right

    frogpilotPlan.lateralCheck = self.lateral_check

    frogpilotPlan.maxAcceleration = float(self.frogpilot_acceleration.max_accel)
    frogpilotPlan.minAcceleration = float(self.frogpilot_acceleration.min_accel)

    # Equinox custom: card hands these to the GM carcontroller for the comma-pedal rate limits
    if frogpilot_toggles.equinox_pedal:
      equinox_pedal = self.frogpilot_acceleration.equinox_pedal
      frogpilotPlan.equinoxPedalLevel = LEVEL_IDS[equinox_pedal.level]
      frogpilotPlan.equinoxPedalAuto = equinox_pedal.is_auto
      frogpilotPlan.equinoxPedalRiseScale = float(equinox_pedal.rise_scale)
      if self.lead_one.status:
        frogpilotPlan.equinoxLeadDistance = float(self.lead_one.dRel)
        frogpilotPlan.equinoxLeadVRel = float(self.lead_one.vRel)
      if self.equinox_engine_brake is not None:
        frogpilotPlan.equinoxEbStrength = float(self.equinox_engine_brake.strength)
        frogpilotPlan.equinoxEbProb = float(self.equinox_engine_brake.prob)
        frogpilotPlan.equinoxEbDepth = float(self.equinox_engine_brake.depth)
        frogpilotPlan.equinoxEbActive = bool(self.equinox_engine_brake.active)
      if self.equinox_brake_places is not None:
        frogpilotPlan.equinoxBrakePlace = self.equinox_brake_places.hud
      if frogpilot_toggles.equinox_soft_return and self.equinox_soft_return is not None:
        frogpilotPlan.equinoxSoftReturn = self.equinox_soft_return.state
      if frogpilot_toggles.equinox_soft_return and self.equinox_free_accel is not None and self.equinox_free_accel.easing and \
         frogpilotPlan.equinoxSoftReturn == 0:
        frogpilotPlan.equinoxSoftReturn = FREE_ACCEL
    frogpilotPlan.equinoxAutoSwitched = self.frogpilot_events.equinox_auto_switched

    if self.frogpilot_following.equinox_follow_active:
      frogpilotPlan.equinoxFollowGapScale = float(self.frogpilot_following.equinox_follow.gap_scale)
      frogpilotPlan.equinoxFollowPhase = self.frogpilot_following.equinox_follow.phase_id

      equinox_launch = self.frogpilot_following.equinox_launch
      frogpilotPlan.equinoxLaunchActive = self.frogpilot_following.equinox_launch_active
      frogpilotPlan.equinoxLaunchFloor = float(equinox_launch.floor_accel)
      frogpilotPlan.equinoxLaunchBoostFactor = float(equinox_launch.boost_factor)
      frogpilotPlan.equinoxLaunchCap = float(equinox_launch.accel_cap)
      frogpilotPlan.equinoxLaunchState = equinox_launch.detector.state
      frogpilotPlan.equinoxStandstillGoRaw = equinox_launch.shadow.would_go_raw
      frogpilotPlan.equinoxStandstillGo = equinox_launch.shadow.would_go

    frogpilotPlan.redLight = self.frogpilot_cem.stop_light_detected

    frogpilotPlan.roadCurvature = self.road_curvature

    frogpilotPlan.slcMapboxSpeedLimit = self.frogpilot_vcruise.slc.mapbox_speed_limit
    frogpilotPlan.slcMapSpeedLimit = self.frogpilot_vcruise.slc.map_speed_limit
    frogpilotPlan.slcNextSpeedLimit = self.frogpilot_vcruise.slc.next_speed_limit
    frogpilotPlan.slcOverriddenSpeed = self.frogpilot_vcruise.slc.overridden_speed
    frogpilotPlan.slcSpeedLimit = self.frogpilot_vcruise.slc_target
    frogpilotPlan.slcSpeedLimitOffset = self.frogpilot_vcruise.slc_offset
    frogpilotPlan.slcSpeedLimitSource = self.frogpilot_vcruise.slc.source
    frogpilotPlan.speedLimitChanged = self.frogpilot_vcruise.slc.speed_limit_changed_timer > DT_MDL
    frogpilotPlan.unconfirmedSlcSpeedLimit = self.frogpilot_vcruise.slc.unconfirmed_speed_limit

    frogpilotPlan.tFollow = float(self.frogpilot_following.t_follow)

    frogpilotPlan.themeUpdateCount = theme_update_count

    frogpilotPlan.vCruise = float(self.v_cruise)

    frogpilotPlan.weatherDaytime = self.frogpilot_weather.is_daytime
    frogpilotPlan.weatherId = self.frogpilot_weather.weather_id

    frogpilotPlan.wheelImageUpdateCount = self.frogpilot_events.wheel_image_update_count

    pm.send("frogpilotPlan", frogpilot_plan_send)
