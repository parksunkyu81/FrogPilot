#!/usr/bin/env python3
import random
import time

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY, CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import TurnDirection
from openpilot.selfdrive.selfdrived.events import ET, EVENT_NAME, FROGPILOT_EVENT_NAME, AlertSize, EventName, FrogPilotEventName, Events

from openpilot.frogpilot.common import frogpilot_paths, frogpilot_variables
from openpilot.frogpilot.controls.lib import equinox_auto_switch, equinox_dpf
from openpilot.frogpilot.controls.lib.equinox_corner import EquinoxCornerWarning, EquinoxSteerLimit
from openpilot.frogpilot.controls.lib.equinox_launch import EquinoxLeadDepart

ALWAYS_ON_LATERAL_WAITING_ALERT_TIME = 10
DEJA_VU_G_FORCE = 0.75
GREEN_LIGHT_LOOKAHEAD = 6
GREEN_LIGHT_TIME = 0.35
RANDOM_EVENTS_CHANCE = 0.01
RANDOM_EVENTS_LENGTH = 5

# Equinox custom: 0.8.14 controlsd TURN_SLOW_KPH / TURN_MOVING_KPH / TURN_SHOW_WHEEL_DEG
EQUINOX_TURN_SLOW_KPH = 10.
EQUINOX_TURN_MOVING_KPH = 2.
EQUINOX_TURN_SHOW_WHEEL_DEG = 30.

# Equinox custom: "출발하세요" waits longer than the stock chime. On 12-17/21/22 (6.8 h, checked against
# the road camera) 0.35 s spoke twice at a red light, 0.5 s at neither
EQUINOX_GREEN_LIGHT_TIME = 0.5

FCW_EVENTS = [FrogPilotEventName.toBeContinued, FrogPilotEventName.yourFrogTriedToKillMe]
STEER_SATURATED_EVENTS = [FrogPilotEventName.firefoxSteerSaturated, FrogPilotEventName.goatSteerSaturated, FrogPilotEventName.thisIsFineSteerSaturated]

class FrogPilotEvents:
  def __init__(self, FrogPilotPlanner, ThemeManager):
    self.frogpilot_planner = FrogPilotPlanner
    self.theme_manager = ThemeManager

    self.events = Events(frogpilot=True)

    self.always_on_lateral_allowed_previously = False
    self.previous_traffic_mode = False
    self.random_event_playing = False
    self.startup_seen = False
    self.stopped_for_light = False
    self.equinox_turn_green = False  # Equinox custom: this green came with a turn signal on

    self.always_on_lateral_waiting_timer = 0
    self.green_light_timer = 0
    self.max_acceleration = 0
    self.random_event_timer = 0
    self.tracked_lead_distance = 0
    self.equinox_corner_warning = EquinoxCornerWarning()  # Equinox custom
    self.equinox_steer_limit = EquinoxSteerLimit()  # Equinox custom
    self.equinox_lead_depart = EquinoxLeadDepart()  # Equinox custom
    self.equinox_dpf_regen = equinox_dpf.UNKNOWN  # Equinox custom
    self.equinox_auto_switched = equinox_auto_switch.to_tell()  # Equinox custom: this object is made anew for every drive
    self.equinox_auto_told = False
    self.equinox_dpf_told = False
    self.equinox_started_at = None

    self.played_events = set()

    self.screen_recorder_events = []

    self.wheel_image_update_count = 0

  def add_wheel_event(self, event):
    self.events.add(event)

    self.theme_manager.update_wheel_image(FROGPILOT_EVENT_NAME[event], random_event=True)
    self.wheel_image_update_count += 1

  def unplayed(self, events):
    return [event for event in events if FROGPILOT_EVENT_NAME[event] not in self.played_events]

  def update(self, long_control_active, sm, frogpilot_toggles):
    current_alert = sm["selfdriveState"].alertType
    current_frogpilot_alert = sm["frogpilotSelfdriveState"].alertType

    alerts_empty = all(sm[state].alertText1 == "" and sm[state].alertText2 == "" for state in ["selfdriveState", "frogpilotSelfdriveState"])

    self.events.clear()

    acceleration = sm["carControl"].actuators.accel

    if long_control_active:
      self.max_acceleration = max(acceleration, self.max_acceleration)
    else:
      self.max_acceleration = 0

    if self.frogpilot_planner.frogpilot_vcruise.forcing_stop:
      self.events.add(FrogPilotEventName.forcingStop)

    if not self.frogpilot_planner.lead_relevant and sm["carState"].standstill and sm["carState"].gearShifter not in frogpilot_variables.NON_DRIVING_GEARS:
      model_moving = np.interp(GREEN_LIGHT_LOOKAHEAD, sm["modelV2"].velocity.t, sm["modelV2"].velocity.x) >= frogpilot_variables.CRUISING_SPEED
      if model_moving:
        self.green_light_timer += DT_MDL
      else:
        self.green_light_timer = 0

      # Equinox custom: waiting to turn, the green for straight on is not the driver's cue. Quiet for the whole
      # of that green, so switching the signal off does not bring a late voice
      signal_on = sm["carState"].leftBlinker or sm["carState"].rightBlinker
      self.equinox_turn_green = frogpilot_toggles.equinox_pedal and model_moving and (signal_on or self.equinox_turn_green)

      green_light_time = EQUINOX_GREEN_LIGHT_TIME if frogpilot_toggles.equinox_pedal else GREEN_LIGHT_TIME
      if self.green_light_timer >= green_light_time - 1e-6 and self.stopped_for_light and frogpilot_toggles.green_light_alert and not self.equinox_turn_green:
        # Equinox custom: the comma-pedal Equinox says "출발하세요" instead of the chime
        self.events.add(FrogPilotEventName.equinoxGreenLight if frogpilot_toggles.equinox_pedal else FrogPilotEventName.greenLight)

      self.stopped_for_light |= self.frogpilot_planner.frogpilot_cem.stop_light_detected
    else:
      self.green_light_timer = 0
      self.stopped_for_light = False
      self.equinox_turn_green = False

    if "holidayActive" not in self.played_events and self.startup_seen and alerts_empty and len(self.events) == 0 and frogpilot_toggles.current_holiday_theme != "stock":
      self.events.add(FrogPilotEventName.holidayActive)

    # Equinox custom: on the comma-pedal Equinox the Lead Departing Alert toggle plays "앞차가 출발했습니다"
    # only when the car is still standing 2 s after the lead left (equinox_launch.EquinoxLeadDepart)
    if frogpilot_toggles.equinox_pedal:
      lead = self.frogpilot_planner.lead_one
      launch = self.frogpilot_planner.frogpilot_following.equinox_launch
      depart = self.equinox_lead_depart.update(DT_MDL, sm["carState"].vEgo, lead.status, lead.modelProb, lead.dRel, lead.vLead,
                                               sm["carState"].gasPressed, launch.standstill_go or launch.shadow.would_go)
      if depart and frogpilot_toggles.lead_departing_alert and sm["carState"].gearShifter not in frogpilot_variables.NON_DRIVING_GEARS:
        self.events.add(FrogPilotEventName.equinoxLeadDeparted)

      # Equinox custom: slowing further switches the steering off at 10 km/h with the wheel turned
      # (the warning before corners past the 300 torque cap was removed on 2026-12-22)
      if self.equinox_corner_warning.update(DT_MDL, sm["carControl"].latActive, sm["carState"].steeringPressed, sm["carState"].vEgo,
                                            sm["carState"].aEgo, sm["carState"].steeringAngleDeg):
        self.events.add(FrogPilotEventName.equinoxHoldWheel)

      # Equinox custom: the full steering torque does not hold this corner, at any speed
      if self.equinox_steer_limit.update(DT_MDL, sm["carControl"].latActive, sm["carState"].steeringPressed, sm["carState"].vEgo,
                                         sm["carControl"].actuators.torque, sm["controlsState"].desiredCurvature, sm["controlsState"].curvature):
        self.events.add(FrogPilotEventName.equinoxSteerLimit)
    elif not sm["carState"].standstill:
      self.tracked_lead_distance = self.frogpilot_planner.lead_one.dRel if self.frogpilot_planner.lead_one.status else 0
    elif self.frogpilot_planner.lead_one.status and sm["carState"].gearShifter not in frogpilot_variables.NON_DRIVING_GEARS:
      if self.tracked_lead_distance == 0:
        self.tracked_lead_distance = self.frogpilot_planner.lead_one.dRel

      lead_departing = self.frogpilot_planner.lead_one.dRel - self.tracked_lead_distance >= 1
      lead_departing &= self.frogpilot_planner.lead_one.vLead >= frogpilot_variables.LEAD_DEPARTURE_SPEED

      if lead_departing and frogpilot_toggles.lead_departing_alert:
        self.events.add(FrogPilotEventName.leadDeparting)
    else:
      self.tracked_lead_distance = 0

    if "nnffLoaded" not in self.played_events and self.startup_seen and alerts_empty and len(self.events) == 0 and self.frogpilot_planner.params.get("NNFFModelName") is not None and frogpilot_toggles.nnff:
      self.events.add(FrogPilotEventName.nnffLoaded)

    if self.random_event_playing:
      self.random_event_timer += DT_MDL

      if self.random_event_timer >= RANDOM_EVENTS_LENGTH:
        if self.theme_manager.restore_wheel_image():
          self.wheel_image_update_count += 1

        self.random_event_playing = False
        self.random_event_timer = 0

    if not self.random_event_playing and frogpilot_toggles.random_events:
      if "accel30" not in self.played_events and 3.5 > self.max_acceleration >= 3.0 and acceleration < 1.5:
        self.add_wheel_event(FrogPilotEventName.accel30)

        self.max_acceleration = 0

      elif "accel35" not in self.played_events and 4.0 > self.max_acceleration >= 3.5 and acceleration < 1.5:
        self.add_wheel_event(FrogPilotEventName.accel35)

        self.max_acceleration = 0

      elif "accel40" not in self.played_events and self.max_acceleration >= 4.0 and acceleration < 1.5:
        self.add_wheel_event(FrogPilotEventName.accel40)

        self.max_acceleration = 0

      if "dejaVuCurve" not in self.played_events and sm["carState"].vEgo > frogpilot_variables.CRUISING_SPEED:
        if abs(self.frogpilot_planner.lateral_acceleration) >= DEJA_VU_G_FORCE * ACCELERATION_DUE_TO_GRAVITY:
          self.events.add(FrogPilotEventName.dejaVuCurve)

      if "hal9000" not in self.played_events and (ET.NO_ENTRY in current_alert or ET.NO_ENTRY in current_frogpilot_alert):
        self.events.add(FrogPilotEventName.hal9000)

      if f"{EVENT_NAME[EventName.steerSaturated]}/" in current_alert or f"{FROGPILOT_EVENT_NAME[FrogPilotEventName.goatSteerSaturated]}/" in current_frogpilot_alert:
        event_choices = self.unplayed(STEER_SATURATED_EVENTS)

        if event_choices and random.random() < RANDOM_EVENTS_CHANCE * DT_MDL:
          event_choice = random.choice(event_choices)

          self.add_wheel_event(event_choice)

          self.random_event_playing |= event_choice == FrogPilotEventName.goatSteerSaturated

      if "vCruise69" not in self.played_events and round(max(sm["carState"].vCruise, sm["carState"].vCruiseCluster) * (1 if frogpilot_toggles.is_metric else CV.KPH_TO_MPH)) == 69:
        self.events.add(FrogPilotEventName.vCruise69)

      if f"{EVENT_NAME[EventName.fcw]}/" in current_alert or f"{EVENT_NAME[EventName.stockAeb]}/" in current_alert:
        event_choices = self.unplayed(FCW_EVENTS)

        if event_choices:
          self.events.add(random.choice(event_choices))

      if "youveGotMail" not in self.played_events and sm["frogpilotCarState"].alwaysOnLateralAllowed and not self.always_on_lateral_allowed_previously and frogpilot_toggles.always_on_lateral:
        if random.random() < RANDOM_EVENTS_CHANCE:
          self.events.add(FrogPilotEventName.youveGotMail)

      self.always_on_lateral_allowed_previously = sm["frogpilotCarState"].alwaysOnLateralAllowed
      self.random_event_playing |= any(frogpilot_variables.RANDOM_EVENT_START <= event <= frogpilot_variables.RANDOM_EVENT_END for event in self.events.names)

    if sm["frogpilotCarState"].alwaysOnLateralSteeringOff:
      self.events.add(FrogPilotEventName.alwaysOnLateralSteeringOff)

    if sm["frogpilotCarState"].alwaysOnLateralWaiting:
      waiting_alert_shown = f"{FROGPILOT_EVENT_NAME[FrogPilotEventName.alwaysOnLateralWaiting]}/" in current_frogpilot_alert
      waiting_alert_shown &= sm["frogpilotSelfdriveState"].hasPriorityAlert or sm["selfdriveState"].alertSize == AlertSize.none

      if waiting_alert_shown:
        self.always_on_lateral_waiting_timer += DT_MDL

      if not frogpilot_variables.IS_COMMA_FOUR or self.always_on_lateral_waiting_timer <= ALWAYS_ON_LATERAL_WAITING_ALERT_TIME:
        self.events.add(FrogPilotEventName.alwaysOnLateralWaiting)
    else:
      self.always_on_lateral_waiting_timer = 0

    if frogpilot_paths.ERROR_LOG_PATH.is_file():
      if frogpilot_toggles.random_events:
        self.events.add(FrogPilotEventName.openpilotCrashedRandomEvent)
      else:
        self.events.add(FrogPilotEventName.openpilotCrashed)

    if sm["frogpilotCarState"].pedalInterceptorNoBrake:
      if sm["carControl"].enabled:
        self.events.add(FrogPilotEventName.pedalInterceptorNoBrake)
      else:
        self.events.add(FrogPilotEventName.pedalInterceptorNoBrakeNoEntry)

    if self.frogpilot_planner.frogpilot_vcruise.slc.speed_limit_changed_timer == DT_MDL and frogpilot_toggles.speed_limit_changed_alert:
      self.events.add(FrogPilotEventName.speedLimitChanged)

    if sm["frogpilotCarState"].speedSensorsDisagree:
      self.events.add(FrogPilotEventName.speedSensorsDisagree)

    self.startup_seen |= f"{FROGPILOT_EVENT_NAME[FrogPilotEventName.customStartupAlert]}/" in current_frogpilot_alert

    if sm["frogpilotCarState"].trafficModeEnabled != self.previous_traffic_mode:
      if sm["frogpilotCarState"].equinoxTrafficAuto:  # Equinox custom: by itself, without a sound
        self.events.add(FrogPilotEventName.equinoxTrafficAuto)
      elif self.previous_traffic_mode:
        self.events.add(FrogPilotEventName.trafficModeInactive)
      else:
        self.events.add(FrogPilotEventName.trafficModeActive)

      self.previous_traffic_mode = sm["frogpilotCarState"].trafficModeEnabled

    # Equinox custom: "DPF 재생 시작" / "DPF 재생 종료", in any gear. Nothing for a regeneration already on when first
    # seen, nor for one that only stops because the engine does.
    dpf_regen = sm["frogpilotCarState"].equinoxDpfRegen
    if self.equinox_dpf_regen == equinox_dpf.OFF and dpf_regen == equinox_dpf.REGENERATING:
      self.events.add(FrogPilotEventName.equinoxDpfStart)
    elif self.equinox_dpf_regen == equinox_dpf.REGENERATING and dpf_regen == equinox_dpf.OFF and sm["frogpilotCarState"].equinoxEngineRpm > 0:
      self.events.add(FrogPilotEventName.equinoxDpfEnd)
    self.equinox_dpf_regen = dpf_regen

    # Equinox custom: "이제 미리 속도를 줄입니다", once, a moment into the drive: the start-up alert is over by then
    if self.equinox_started_at is None:
      self.equinox_started_at = time.monotonic()
    if self.equinox_auto_switched and not self.equinox_auto_told and time.monotonic() - self.equinox_started_at >= equinox_auto_switch.TELL_AT_S:
      self.events.add(FrogPilotEventName.equinoxAutoSwitched)
      self.equinox_auto_told = True

    # Equinox custom: "DPF 재생이 가까워졌습니다", decided once with the % the engine told at start-up
    dpf_near_at = equinox_dpf.NEAR_AT_S + (equinox_dpf.NEAR_LATER_S if self.equinox_auto_switched else 0.)
    if not self.equinox_dpf_told and time.monotonic() - self.equinox_started_at >= dpf_near_at:
      if dpf_regen != equinox_dpf.REGENERATING and sm["frogpilotCarState"].equinoxDpfSoot >= equinox_dpf.NEAR_PCT:
        self.events.add(FrogPilotEventName.equinoxDpfNear)
      self.equinox_dpf_told = True

    turn_direction = sm["frogpilotModelV2"].turnDirection
    if frogpilot_toggles.equinox_lane_change and turn_direction in (TurnDirection.turnLeft, TurnDirection.turnRight):
      # Equinox custom: 0.8.14 "좌회전 중 / 우회전 중", only while the car is turning: the desire
      # stays out while it waits at a light or creeps in the turn queue (0.8.14 controlsd).
      turn_left = turn_direction == TurnDirection.turnLeft
      wheel_toward = sm["carState"].steeringAngleDeg * (1. if turn_left else -1.)
      v_ego = sm["carState"].vEgo
      if v_ego >= EQUINOX_TURN_SLOW_KPH * CV.KPH_TO_MS or (v_ego > EQUINOX_TURN_MOVING_KPH * CV.KPH_TO_MS and wheel_toward > EQUINOX_TURN_SHOW_WHEEL_DEG):
        self.events.add(FrogPilotEventName.equinoxTurningLeft if turn_left else FrogPilotEventName.equinoxTurningRight)
    elif turn_direction == TurnDirection.turnLeft:
      self.events.add(FrogPilotEventName.turningLeft)
    elif turn_direction == TurnDirection.turnRight:
      self.events.add(FrogPilotEventName.turningRight)

    if self.screen_recorder_events and alerts_empty and len(self.events) == 0:
      self.events.add(self.screen_recorder_events.pop(0))

    self.played_events.update(FROGPILOT_EVENT_NAME[event] for event in self.events.names)
