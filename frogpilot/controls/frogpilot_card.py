#!/usr/bin/env python3
import time

import cereal.messaging as messaging

from opendbc.car import create_button_events, structs
from opendbc.car.gm.values import CAR as GM
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import CRUISE_LONG_PRESS, ButtonType

from openpilot.frogpilot.common import frogpilot_variables
from openpilot.frogpilot.controls.lib.always_on_lateral import AlwaysOnLateral
from openpilot.frogpilot.controls.lib.equinox_auto_traffic import EquinoxAutoTraffic
from openpilot.frogpilot.controls.lib.equinox_dpf import EquinoxDpf
from openpilot.frogpilot.controls.lib.equinox_trip import EquinoxTrip

class FrogPilotCard:
  def __init__(self, CP, FPCP, frogpilot_toggles):
    self.CP = CP

    self.params = Params(return_defaults=True)

    self.car_safety_mode_set = False
    self.distance_pressed_previously = False
    self.force_coast = False
    self.manual_transmission = CP.transmissionType == structs.CarParams.TransmissionType.manual
    self.onroad_distance_button = False
    self.pause_lateral = False
    self.pause_longitudinal = False
    self.rx_checks_invalid = False
    # Equinox custom: Traffic is one of the four profiles of the HUD's TR tile, so it is kept like the others
    self.equinox_pedal = CP.openpilotLongitudinalControl and CP.carFingerprint == GM.CHEVROLET_EQUINOX_CC and CP.enableGasInterceptorDEPRECATED
    self.traffic_mode_enabled = bool(self.equinox_pedal and self.params.get_bool("EquinoxTrafficMode"))
    self.equinox_auto_traffic = EquinoxAutoTraffic(self.traffic_mode_enabled) if self.equinox_pedal else None
    self.equinox_trip = EquinoxTrip() if CP.carFingerprint == GM.CHEVROLET_EQUINOX_CC else None
    self.equinox_dpf = EquinoxDpf() if CP.carFingerprint == GM.CHEVROLET_EQUINOX_CC else None

    self.accel_press_count = 0
    self.decel_press_count = 0
    self.experimental_mode_press_count = 0
    self.gap_counter = 0
    self.lkas_button_press_count = 0

    self.long_press_threshold = CRUISE_LONG_PRESS * (1.5 if self.CP.brand == "gm" else 1)
    self.very_long_press_threshold = CRUISE_LONG_PRESS * 5

    self.always_on_lateral = AlwaysOnLateral(CP, FPCP, frogpilot_toggles)

    self.ui_event_sock = messaging.sub_sock("frogpilotUIEvent")

  def handle_button_event(self, function, sm, frogpilot_toggles):
    if sm["carControl"].longActive and function == frogpilot_variables.BUTTON_FUNCTIONS["EXPERIMENTAL_MODE"]:
      self.handle_experimental_mode(sm, frogpilot_toggles)
    elif sm["carControl"].longActive and function == frogpilot_variables.BUTTON_FUNCTIONS["FORCE_COAST"]:
      self.force_coast = not self.force_coast
    elif function == frogpilot_variables.BUTTON_FUNCTIONS["PAUSE_LATERAL"]:
      self.pause_lateral = not self.pause_lateral
    elif (sm["carControl"].longActive or self.pause_longitudinal) and function == frogpilot_variables.BUTTON_FUNCTIONS["PAUSE_LONGITUDINAL"]:
      self.pause_longitudinal = not self.pause_longitudinal
    elif sm["carControl"].longActive and function == frogpilot_variables.BUTTON_FUNCTIONS["TRAFFIC_MODE"]:
      self.set_traffic_mode(not self.traffic_mode_enabled)

  def set_traffic_mode(self, enabled, driver=True):
    if driver and self.equinox_auto_traffic is not None:
      self.equinox_auto_traffic.driver(time.monotonic(), enabled)
    if enabled != self.traffic_mode_enabled:
      self.traffic_mode_enabled = enabled
      if self.equinox_pedal:
        self.params.put_bool_nonblocking("EquinoxTrafficMode", enabled)

  def update_auto_traffic(self, carState, parked, sm):
    auto = self.equinox_auto_traffic
    if auto.update(time.monotonic(), time.time(), carState.vEgo, parked, sm["frogpilotPlan"].equinoxLeadDistance > 0.,
                   sm["selfdriveState"].personality.raw):
      self.set_traffic_mode(auto.traffic, driver=False)
      # the tile goes through Relaxed on the way to Traffic: back to the step from before that
      if not auto.traffic and auto.back is not None and auto.back != auto.personality:
        self.params.put_nonblocking("LongitudinalPersonality", auto.back)

  def handle_experimental_mode(self, sm, frogpilot_toggles):
    if frogpilot_toggles.conditional_experimental_mode or frogpilot_toggles.slc_fallback_experimental_mode:
      self.experimental_mode_press_count += 1
    else:
      self.params.put_bool_nonblocking("ExperimentalMode", not sm["selfdriveState"].experimentalMode)

  def update(self, carState, frogpilotCarState, sm, frogpilot_toggles):
    onroad_distance_button_events = []
    for msg in messaging.drain_sock(self.ui_event_sock):
      if msg.frogpilotUIEvent.which() == "distanceButtonPressed":
        onroad_distance_button = msg.frogpilotUIEvent.distanceButtonPressed
        onroad_distance_button_events += create_button_events(onroad_distance_button, self.onroad_distance_button, {1: ButtonType.gapAdjustCruise})
        self.onroad_distance_button = onroad_distance_button
      elif self.equinox_pedal and msg.frogpilotUIEvent.which() == "equinoxTrafficMode":
        self.set_traffic_mode(msg.frogpilotUIEvent.equinoxTrafficMode)

    if onroad_distance_button_events:
      carState.buttonEvents = [*(be.copy() for be in carState.buttonEvents), *onroad_distance_button_events]

    frogpilotCarState.distancePressed |= self.onroad_distance_button

    panda_states = [panda_state for panda_state in sm["pandaStates"] if panda_state.safetyModel == self.CP.safetyConfigs[-1].safetyModel]

    self.car_safety_mode_set = len(panda_states) > 0

    if any(be.pressed and be.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for be in carState.buttonEvents):
      self.accel_press_count += 1

    if any(be.pressed and be.type == ButtonType.decelCruise for be in carState.buttonEvents):
      self.decel_press_count += 1

    if frogpilotCarState.distancePressed:
      self.gap_counter += 1
    elif not self.distance_pressed_previously:
      self.gap_counter = 0

    self.distance_pressed_previously = frogpilotCarState.distancePressed

    if not frogpilotCarState.distancePressed and 1 <= self.gap_counter < self.long_press_threshold:
      self.handle_button_event(frogpilot_toggles.distance_button_function, sm, frogpilot_toggles)
    elif frogpilotCarState.distancePressed and self.gap_counter == self.long_press_threshold:
      self.handle_button_event(frogpilot_toggles.distance_long_button_function, sm, frogpilot_toggles)
    elif frogpilotCarState.distancePressed and self.gap_counter == self.very_long_press_threshold:
      self.handle_button_event(frogpilot_toggles.distance_long_button_function, sm, frogpilot_toggles)
      self.handle_button_event(frogpilot_toggles.distance_very_long_button_function, sm, frogpilot_toggles)

    if any(be.pressed and be.type == ButtonType.lkas for be in carState.buttonEvents):
      self.lkas_button_press_count += 1
      self.handle_button_event(frogpilot_toggles.lkas_button_function, sm, frogpilot_toggles)

    self.force_coast &= not (carState.brakePressed or carState.gasPressed)

    frogpilotCarState.speedSensorsDisagree &= carState.canValid

    self.rx_checks_invalid = any(panda_state.safetyRxChecksInvalid for panda_state in panda_states)
    self.always_on_lateral.update(carState, frogpilotCarState, sm, frogpilot_toggles, self.rx_checks_invalid)

    frogpilotCarState.accelPressCount = self.accel_press_count
    frogpilotCarState.decelPressCount = self.decel_press_count
    frogpilotCarState.distanceLongPressed = self.very_long_press_threshold > self.gap_counter >= self.long_press_threshold
    frogpilotCarState.distanceVeryLongPressed = self.gap_counter >= self.very_long_press_threshold
    frogpilotCarState.experimentalModePressCount = self.experimental_mode_press_count
    frogpilotCarState.forceCoast = self.force_coast
    frogpilotCarState.lkasButtonPressCount = self.lkas_button_press_count
    frogpilotCarState.parked = carState.gearShifter == frogpilot_variables.GearShifter.park or (self.manual_transmission and carState.standstill)
    frogpilotCarState.pauseLateral = self.pause_lateral
    # Equinox custom: the car can also pause longitudinal (the pedal Equinox's MAIN button)
    frogpilotCarState.pauseLongitudinal = self.pause_longitudinal or frogpilotCarState.pauseLongitudinal
    if self.equinox_auto_traffic is not None:
      self.update_auto_traffic(carState, frogpilotCarState.parked, sm)
      frogpilotCarState.equinoxTrafficAuto = self.equinox_auto_traffic.reason
    frogpilotCarState.trafficModeEnabled = self.traffic_mode_enabled
    frogpilotCarState.vEgo = carState.vEgo

    # Equinox custom: totals of this drive for the summary shown in P, and the fuel cut for the HUD
    if self.equinox_trip is not None:
      self.equinox_trip.update(time.monotonic(), carState.vEgo, carState.standstill, carState.canValid, frogpilotCarState.equinoxFuelCounter,
                              frogpilotCarState.equinoxFuelCut, carState.brakePressed)
      frogpilotCarState.equinoxTripMovingTime = self.equinox_trip.moving_time
      frogpilotCarState.equinoxTripDistance = self.equinox_trip.distance
      frogpilotCarState.equinoxTripFuel = self.equinox_trip.fuel
      frogpilotCarState.equinoxFuelCut = self.equinox_trip.fuel_cut
      frogpilotCarState.equinoxTripFuelCutTime = self.equinox_trip.fuel_cut_time
      frogpilotCarState.equinoxTripBrakes = self.equinox_trip.brakes

    # Equinox custom: the car state has what the CAN says now, the HUD and the voices need it debounced and timed
    if self.equinox_dpf is not None:
      self.equinox_dpf.update(time.monotonic(), frogpilotCarState.equinoxDpfRegen, frogpilotCarState.equinoxDpfSoot)
      frogpilotCarState.equinoxDpfRegen = self.equinox_dpf.state
      frogpilotCarState.equinoxDpfRegenTime = self.equinox_dpf.regen_time
      frogpilotCarState.equinoxDpfRegenLeft = self.equinox_dpf.regen_left
      frogpilotCarState.equinoxDpfSoot = self.equinox_dpf.soot
      frogpilotCarState.equinoxTripDpfTime = self.equinox_dpf.trip_time

    return frogpilotCarState
