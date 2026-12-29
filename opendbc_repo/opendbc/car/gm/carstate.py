import copy
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gm.values import CAMERA_ACC_CAR, CAR, CC_ONLY_CAR, GMFlags, DBC, AccState, CruiseButtons, STEER_THRESHOLD, SDGM_CAR, ALT_ACCS

ButtonType = structs.CarState.ButtonEvent.Type
TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation

STANDSTILL_THRESHOLD = 10 * 0.0311

# Equinox custom: EquinoxTirePressure comes about once a second; older than this it is unknown
TIRE_PRESSURE_TIMEOUT_NS = 10_000_000_000
# Equinox custom: AcceleratorPedal (0x1A1) comes at 40 Hz
DPF_REGEN_TIMEOUT_NS = 1_000_000_000
# Equinox custom: ECMCruiseControl (0x3D1) comes at 10 Hz
FUEL_CUT_TIMEOUT_NS = 1_000_000_000
# Equinox custom: a 4 byte answer to "read 0x336A", the soot in the particulate filter
DPF_SOOT_HEADER = 0x0462336A

BUTTONS_DICT = {CruiseButtons.RES_ACCEL: ButtonType.accelCruise, CruiseButtons.DECEL_SET: ButtonType.decelCruise,
                CruiseButtons.MAIN: ButtonType.mainCruise, CruiseButtons.CANCEL: ButtonType.cancel}

# OPGM variables
GearShifter = structs.CarState.GearShifter


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["ECMPRDNL2"]["PRNDL2"]
    self.cluster_speed_hyst_gap = CV.KPH_TO_MS / 2.
    self.cluster_min_speed = CV.KPH_TO_MS / 2.

    self.loopback_lka_steering_cmd_updated = False
    self.loopback_lka_steering_cmd_ts_nanos = 0
    self.pt_lka_steering_cmd_counter = 0
    self.cam_lka_steering_cmd_counter = 0
    self.buttons_counter = 0

    self.distance_button = 0

    # OPGM variables
    self.single_pedal_mode = False

    # FrogPilot variables
    self.cruise_main_off_seen = False

    # Equinox custom: on the pedal Equinox the MAIN button only switches the pedal (ACC).
    # MAIN off = ACC works, MAIN on = pedal paused (0.8.14 polarity). Engaging with SET/RES
    # and steering do not depend on MAIN, so cruiseState.available is always on.
    self.equinox_main_pauses_long = CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC and bool(CP.flags & GMFlags.PEDAL_LONG.value)
    self.equinox_main_paused = False
    # park brake bit that came on at a standstill (Auto Hold), see update
    self.equinox_standstill_hold = False
    self.equinox_park_brake_prev = True  # a brake already on at startup is a real park brake

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        # The ECM allows enabling on falling edge of set, but only rising edge of resume
        if (b.type == ButtonType.accelCruise and b.pressed) or \
          (b.type == ButtonType.decelCruise and not b.pressed):
          return True
    return False

  def update(self, can_parsers) -> structs.CarState:
    pt_cp = can_parsers[Bus.pt]
    cam_cp = can_parsers[Bus.cam]
    loopback_cp = can_parsers[Bus.loopback]

    ret = structs.CarState()

    prev_cruise_buttons = self.cruise_buttons
    prev_distance_button = self.distance_button
    self.cruise_buttons = pt_cp.vl["ASCMSteeringButton"]["ACCButtons"]
    self.distance_button = pt_cp.vl["ASCMSteeringButton"]["DistanceButton"]
    self.buttons_counter = pt_cp.vl["ASCMSteeringButton"]["RollingCounter"]
    self.pscm_status = copy.copy(pt_cp.vl["PSCMStatus"])

    # Variables used for avoiding LKAS faults
    self.loopback_lka_steering_cmd_updated = len(loopback_cp.vl_all["ASCMLKASteeringCmd"]["RollingCounter"]) > 0
    if self.loopback_lka_steering_cmd_updated:
      self.loopback_lka_steering_cmd_ts_nanos = loopback_cp.ts_nanos["ASCMLKASteeringCmd"]["RollingCounter"]
    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      self.pt_lka_steering_cmd_counter = pt_cp.vl["ASCMLKASteeringCmd"]["RollingCounter"]
      self.cam_lka_steering_cmd_counter = cam_cp.vl["ASCMLKASteeringCmd"]["RollingCounter"]

    # This is to avoid a fault where you engage while still moving backwards after shifting to D.
    # An Equinox has been seen with an unsupported status (3), so only check if either wheel is in reverse (2)
    left_whl_sign = -1 if pt_cp.vl["EBCMWheelSpdRear"]["RLWheelDir"] == 2 else 1
    right_whl_sign = -1 if pt_cp.vl["EBCMWheelSpdRear"]["RRWheelDir"] == 2 else 1
    self.parse_wheel_speeds(ret,
      left_whl_sign * pt_cp.vl["EBCMWheelSpdFront"]["FLWheelSpd"],
      right_whl_sign * pt_cp.vl["EBCMWheelSpdFront"]["FRWheelSpd"],
      left_whl_sign * pt_cp.vl["EBCMWheelSpdRear"]["RLWheelSpd"],
      right_whl_sign * pt_cp.vl["EBCMWheelSpdRear"]["RRWheelSpd"],
    )
    # sample rear wheel speeds to match the safety which only uses the rear CAN message
    # standstill=True if ECM allows engagement with brake
    ret.standstill = abs(pt_cp.vl["EBCMWheelSpdRear"]["RLWheelSpd"]) <= STANDSTILL_THRESHOLD and \
                     abs(pt_cp.vl["EBCMWheelSpdRear"]["RRWheelSpd"]) <= STANDSTILL_THRESHOLD

    if pt_cp.vl["ECMPRDNL2"]["ManualMode"] == 1:
      ret.gearShifter = self.parse_gear_shifter("T")
    else:
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(pt_cp.vl["ECMPRDNL2"]["PRNDL2"], None))

    ret.brake = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"]
    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      ret.brakePressed = pt_cp.vl["ECMEngineStatus"]["BrakePressed"] != 0
    else:
      # Some Volt 2016-17 have loose brake pedal push rod retainers which causes the ECM to believe
      # that the brake is being intermittently pressed without user interaction.
      # To avoid a cruise fault we need to use a conservative brake position threshold
      # https://static.nhtsa.gov/odi/tsbs/2017/MC-10137629-9999.pdf
      ret.brakePressed = ret.brake >= 8

    # Regen braking is braking
    if self.CP.transmissionType == TransmissionType.direct:
      ret.regenBraking = pt_cp.vl["EBCMRegenPaddle"]["RegenPaddle"] != 0

    if self.CP.enableGasInterceptorDEPRECATED:
      gas = (pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS"] + pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"]) / 2.
      # Panda 550 threshold = 16.1. Set lower to avoid panda blocking messages and GasInterceptor faulting.
      threshold = 10 if self.CP.carFingerprint in CAMERA_ACC_CAR else 4
      ret.gasPressed = gas > threshold
    else:
      ret.gasPressed = pt_cp.vl["AcceleratorPedal2"]["AcceleratorPedal2"] / 254. > 1e-5

    ret.steeringAngleDeg = pt_cp.vl["PSCMSteeringAngle"]["SteeringWheelAngle"]
    ret.steeringRateDeg = pt_cp.vl["PSCMSteeringAngle"]["SteeringWheelRate"]
    ret.steeringTorque = pt_cp.vl["PSCMStatus"]["LKADriverAppldTrq"]
    ret.steeringTorqueEps = pt_cp.vl["PSCMStatus"]["LKATorqueDelivered"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD

    # 0 inactive, 1 active, 2 temporarily limited, 3 failed
    self.lkas_status = pt_cp.vl["PSCMStatus"]["LKATorqueDeliveredStatus"]
    ret.steerFaultTemporary = self.lkas_status == 2
    ret.steerFaultPermanent = self.lkas_status == 3

    # 1 - open, 0 - closed
    ret.doorOpen = (pt_cp.vl["BCMDoorBeltStatus"]["FrontLeftDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["FrontRightDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["RearLeftDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["RearRightDoor"] == 1)

    # 1 - latched
    ret.seatbeltUnlatched = pt_cp.vl["BCMDoorBeltStatus"]["LeftSeatBelt"] == 0
    ret.leftBlinker = pt_cp.vl["BCMTurnSignals"]["TurnSignals"] == 1
    ret.rightBlinker = pt_cp.vl["BCMTurnSignals"]["TurnSignals"] == 2

    ret.parkingBrake = pt_cp.vl["BCMGeneralPlatformStatus"]["ParkBrakeSwActive"] == 1
    if self.equinox_main_pauses_long:
      # Equinox custom: Auto Hold sets this bit once the car stops and the brake is released, which
      # disengaged openpilot at every stop. A park brake that comes on at a standstill is treated as
      # Auto Hold and ignored until it releases (the pedal lifts it when openpilot pulls away), as
      # 0.8.14 did. Coming on while moving still disengages; P still disengages as wrongGear.
      if not ret.parkingBrake:
        self.equinox_standstill_hold = False
      elif ret.standstill and not self.equinox_park_brake_prev:
        self.equinox_standstill_hold = True
      self.equinox_park_brake_prev = ret.parkingBrake
      if self.equinox_standstill_hold:
        ret.parkingBrake = False
    ret.cruiseState.available = pt_cp.vl["ECMEngineStatus"]["CruiseMainOn"] != 0
    if self.equinox_main_pauses_long:
      # panda does the same with FLAG_GM_IGNORE_MAIN, so both see MAIN as always on
      self.equinox_main_paused = ret.cruiseState.available
      ret.cruiseState.available = True
      self.fp_ret.pauseLongitudinal = self.equinox_main_paused
    ret.espDisabled = pt_cp.vl["ESPStatus"]["TractionControlOn"] != 1
    ret.accFaulted = (pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.FAULTED or
                      pt_cp.vl["EBCMFrictionBrakeStatus"]["FrictionBrakeUnavailable"] == 1)

    ret.cruiseState.enabled = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] != AccState.OFF
    ret.cruiseState.standstill = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.STANDSTILL
    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      if self.CP.carFingerprint not in ALT_ACCS and self.CP.carFingerprint not in CC_ONLY_CAR:
        ret.cruiseState.speed = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCSpeedSetpoint"] * CV.KPH_TO_MS
        # This FCW signal only works for SDGM cars. CAM cars send FCW on GMLAN but this bit is always 0 for them
        ret.stockFcw = cam_cp.vl["ASCMActiveCruiseControlStatus"]["FCWAlert"] != 0
        if self.CP.pcmCruise:
          # openpilot controls nonAdaptive when not pcmCruise
          ret.cruiseState.nonAdaptive = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCCruiseState"] not in (2, 3)
      else:
        ret.cruiseState.speed = pt_cp.vl["ECMCruiseControl"]["CruiseSetSpeed"] * CV.KPH_TO_MS

      if self.CP.carFingerprint not in SDGM_CAR:
        ret.stockAeb = cam_cp.vl["AEBCmd"]["AEBCmdActive"] != 0

    if self.CP.enableBsm:
      ret.leftBlindspot = pt_cp.vl["BCMBlindSpotMonitor"]["LeftBSM"] == 1
      ret.rightBlindspot = pt_cp.vl["BCMBlindSpotMonitor"]["RightBSM"] == 1

    # Don't add event if transitioning from INIT, unless it's to an actual button
    if self.cruise_buttons != CruiseButtons.UNPRESS or prev_cruise_buttons != CruiseButtons.INIT:
      ret.buttonEvents = [
        *create_button_events(self.cruise_buttons, prev_cruise_buttons, BUTTONS_DICT,
                              unpressed_btn=CruiseButtons.UNPRESS),
        *create_button_events(self.distance_button, prev_distance_button,
                              {1: ButtonType.gapAdjustCruise})
      ]

    if ret.vEgo < self.CP.minSteerSpeed:
      ret.lowSpeedAlert = True

    # OPGM variables
    if self.CP.carFingerprint in CC_ONLY_CAR:
      ret.accFaulted = False

      ret.cruiseState.enabled = pt_cp.vl["ECMCruiseControl"]["CruiseActive"] != 0

    if self.CP.transmissionType == TransmissionType.direct:
      self.single_pedal_mode = ret.gearShifter == GearShifter.low or pt_cp.vl["EVDriveMode"]["SinglePedalModeActive"] == 1

    # FrogPilot variables
    if self.CP.transmissionType == TransmissionType.direct:
      self.single_pedal_mode |= ret.regenBraking and ret.gearShifter == GearShifter.manumatic
      self.fp_ret.pedalInterceptorNoBrake = bool(self.CP.flags & GMFlags.PEDAL_LONG.value) and self.CP.openpilotLongitudinalControl and not self.single_pedal_mode

    if pt_cp.can_valid and not ret.cruiseState.available:
      self.cruise_main_off_seen = True

    self.fp_ret.sportGear = pt_cp.vl["SportMode"]["SportMode"] == 1

    # Equinox custom: gear and engine speed for the HUD (TASK-249/250)
    if self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC:
      self.fp_ret.equinoxGear = int(pt_cp.vl["ECMPRDNL2"]["EquinoxGear"])
      self.fp_ret.equinoxGearTarget = int(pt_cp.vl["ECMPRDNL2"]["EquinoxGearTarget"])
      self.fp_ret.equinoxEngineRpm = float(pt_cp.vl["ECMEngineStatus"]["EngineRPM"])
      self.fp_ret.equinoxParkBrake = pt_cp.vl["BCMGeneralPlatformStatus"]["ParkBrakeSwActive"] == 1

      # Tire pressures for the HUD, kPa. The wheel speeds' time stands for now; 0 and 0xFF are not pressures.
      tires = pt_cp.vl["EquinoxTirePressure"]
      tires_ts = pt_cp.ts_nanos["EquinoxTirePressure"]["LFPressure"]
      now_ts = pt_cp.ts_nanos["EBCMWheelSpdRear"]["RLWheelSpd"]
      tires_fresh = tires_ts > 0 and now_ts - tires_ts < TIRE_PRESSURE_TIMEOUT_NS
      for wheel in ("LF", "RF", "LR", "RR"):
        pressure = tires[f"{wheel}Pressure"]
        known = tires_fresh and tires[f"{wheel}PressureInvalid"] == 0 and 0 < pressure < 1020
        setattr(self.fp_ret, f"equinoxTirePressure{wheel}", pressure if known else 0.)

      self.fp_ret.equinoxFuelCounter = int(pt_cp.vl["EquinoxFuelUsed"]["FuelCounter"])
      self.fp_ret.equinoxFuelLevel = pt_cp.vl["EquinoxFuelLevel"]["FuelLevel"]

      # Fuel cut as the CAN has it now. FrogPilotCard holds and times it (equinox_trip.EquinoxTrip).
      cut_ts = pt_cp.ts_nanos["ECMCruiseControl"]["EquinoxFuelCut"]
      cut_fresh = cut_ts > 0 and now_ts - cut_ts < FUEL_CUT_TIMEOUT_NS
      self.fp_ret.equinoxFuelCut = cut_fresh and pt_cp.vl["ECMCruiseControl"]["EquinoxFuelCut"] != 0

      # Particulate filter, as the CAN has it now: 0 not seen, 1 off, 2 regenerating, and the soot if an OBD device
      # just asked for it (0 none, an empty filter 1). FrogPilotCard debounces and keeps them (equinox_dpf.EquinoxDpf).
      dpf_ts = pt_cp.ts_nanos["AcceleratorPedal"]["EquinoxDpfRegen"]
      dpf_fresh = dpf_ts > 0 and now_ts - dpf_ts < DPF_REGEN_TIMEOUT_NS
      self.fp_ret.equinoxDpfRegen = 1 + int(pt_cp.vl["AcceleratorPedal"]["EquinoxDpfRegen"]) if dpf_fresh else 0
      answers = pt_cp.vl_all["EquinoxEngineDiag"]
      soot = [value for header, value in zip(answers["Header"], answers["Value"], strict=True) if header == DPF_SOOT_HEADER]
      self.fp_ret.equinoxDpfSoot = max(int(soot[-1]), 1) if soot else 0

    return ret

  @staticmethod
  def get_can_parsers(CP):
    pt_messages = []
    if CP.networkLocation == NetworkLocation.fwdCamera:
      pt_messages += [
        ("ASCMLKASteeringCmd", float('nan')),
      ]

    # OPGM variables
    if CP.transmissionType == TransmissionType.direct:
      pt_messages += [
        ("EVDriveMode", float('nan')),
      ]

    # FrogPilot variables
    pt_messages += [
      ("SportMode", float('nan')),
    ]

    # Equinox custom: only for the HUD, so its absence must never make the CAN invalid
    if CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC:
      pt_messages += [
        ("EquinoxTirePressure", float('nan')),
        ("EquinoxFuelUsed", float('nan')),
        ("EquinoxFuelLevel", float('nan')),
        ("AcceleratorPedal", float('nan')),
        ("EquinoxEngineDiag", float('nan')),
      ]

    loopback_messages = [
      ("ASCMLKASteeringCmd", float('nan')),
    ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
      Bus.loopback: CANParser(DBC[CP.carFingerprint][Bus.pt], loopback_messages, 128),
    }
