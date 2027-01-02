import copy
from collections import deque
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gm.values import CAR, CC_ONLY_CAR, DBC, DISTANCE_MENU_CAR, PEDAL_NO_REGEN_CAR, AccState, CruiseButtons, STEER_THRESHOLD, \
                                  SDGM_CAR, ALT_ACCS, ASCM_INT, GMFlags

from openpilot.cereal import custom

from openpilot.frogpilot.car.tunes import frogpilot_gm_tune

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

# OPGM variables
PEDAL_PRESSED_THRESHOLD = 550  # a Bolt pedal's two sensors average 442 to 460 with no foot on it, and the car itself sees gas from about 510

BUTTONS_DICT = {CruiseButtons.RES_ACCEL: ButtonType.accelCruise, CruiseButtons.DECEL_SET: ButtonType.decelCruise,
                CruiseButtons.MAIN: ButtonType.mainCruise, CruiseButtons.CANCEL: ButtonType.cancel}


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
    self.button_msgs = deque(maxlen=4)

    # Equinox custom
    self.equinox_ret = custom.EquinoxCarState.new_message()

    # On the pedal Equinox the MAIN button only switches the pedal (ACC).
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

      # OPGM variables
      if not self.CP.flags & GMFlags.NO_CAMERA:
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

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      ret.brakePressed = pt_cp.vl["ECMEngineStatus"]["BrakePressed"] != 0
      if self.CP.minEnableSpeed > 0 and self.CP.carFingerprint not in (ASCM_INT | CC_ONLY_CAR):
        # Engaging at a standstill is allowed with the brake pressed, but the ECM faults below this position
        ret.carNotReady = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"] < 20 and ret.brakePressed and ret.standstill
    else:
      # Some Volt 2016-17 have loose brake pedal push rod retainers which causes the ECM to believe
      # that the brake is being intermittently pressed without user interaction.
      # To avoid a cruise fault we need to use a conservative brake position threshold
      # https://static.nhtsa.gov/odi/tsbs/2017/MC-10137629-9999.pdf
      ret.brakePressed = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"] >= 8

    # Regen braking is braking
    if self.CP.transmissionType == TransmissionType.direct:
      ret.regenBraking = pt_cp.vl["EBCMRegenPaddle"]["RegenPaddle"] != 0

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
      self.equinox_main_paused = ret.cruiseState.available
      ret.cruiseState.available = True
    ret.espDisabled = pt_cp.vl["ESPStatus"]["TractionControlOn"] != 1
    ret.accFaulted = (pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.FAULTED or
                      pt_cp.vl["EBCMFrictionBrakeStatus"]["FrictionBrakeUnavailable"] == 1)

    ret.cruiseState.enabled = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] != AccState.OFF
    ret.cruiseState.standstill = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.STANDSTILL
    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      if self.CP.carFingerprint not in (ALT_ACCS | CC_ONLY_CAR) and not self.CP.flags & GMFlags.NO_CAMERA:
        ret.cruiseState.speed = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCSpeedSetpoint"] * CV.KPH_TO_MS
        # This FCW signal only works for SDGM cars. CAM cars send FCW on GMLAN but this bit is always 0 for them
        ret.stockFcw = cam_cp.vl["ASCMActiveCruiseControlStatus"]["FCWAlert"] != 0
        if self.CP.pcmCruise and self.CP.carFingerprint not in ASCM_INT:
          # openpilot controls nonAdaptive when not pcmCruise. A Volt before 2019 has no non-adaptive mode and always reads 0
          ret.cruiseState.nonAdaptive = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCCruiseState"] not in (2, 3)

        # FrogPilot variables
        if self.CP.carFingerprint in DISTANCE_MENU_CAR:
          self.fp_ret.leadDistanceBars = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCGapLevel"]
      elif self.CP.carFingerprint in (ALT_ACCS | CC_ONLY_CAR):
        ret.cruiseState.speed = pt_cp.vl["ECMCruiseControl"]["CruiseSetSpeed"] * CV.KPH_TO_MS

      if self.CP.carFingerprint not in (SDGM_CAR | ASCM_INT) and not self.CP.flags & GMFlags.NO_CAMERA:
        ret.stockAeb = cam_cp.vl["AEBCmd"]["AEBCmdActive"] != 0

    if self.CP.flags & GMFlags.HAS_BSM:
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

    if self.CP.carFingerprint in ASCM_INT or (self.CP.carFingerprint == CAR.CHEVROLET_VOLT_MODIFIED and self.CP.flags & GMFlags.HAS_PEDAL):
      # The loose push rod above also turns on the ECM's brake flag, so this reads the brake module's pedal position, at 8 as stock reads the ECM's
      ret.brakePressed = pt_cp.vl["EBCMBrakePedalPosition"]["BrakePedalPosition"] >= 8

    # OPGM variables
    if self.CP.carFingerprint in CC_ONLY_CAR and len(pt_cp.vl_all["ASCMSteeringButton"]["RollingCounter"]) > 0:
      self.button_msgs.append(copy.copy(pt_cp.vl["ASCMSteeringButton"]))

    # Without ACC, the brake module can report ACC braking as unavailable for the whole drive
    if self.CP.carFingerprint == CAR.CHEVROLET_SUBURBAN_CC:
      ret.accFaulted = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.FAULTED
    elif self.CP.carFingerprint in CC_ONLY_CAR:
      ret.accFaulted = False
      ret.cruiseState.enabled = pt_cp.vl["ECMEngineStatus"]["CruiseActive"] != 0

    if self.CP.flags & GMFlags.HAS_PEDAL:
      ret.gasPressed = (pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS"] + pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"]) // 2 > PEDAL_PRESSED_THRESHOLD

      # FrogPilot variables
      self.fp_ret.pedalFaulted = pt_cp.vl["GAS_SENSOR"]["STATE"] != 0

    if self.CP.flags & GMFlags.PEDAL_LONG and self.CP.carFingerprint not in PEDAL_NO_REGEN_CAR:
      self.single_pedal_mode = pt_cp.vl["EVDriveMode"]["SinglePedalModeActive"] == 1

      # FrogPilot variables
      self.motor_accel = pt_cp.vl["MotorTorque"]["MotorTorque"] * frogpilot_gm_tune.MOTOR_ACCEL_PER_COUNT
      self.motor_accel_floor = pt_cp.vl["DriverTorqueRequest"]["DriverTorqueFloor"] * frogpilot_gm_tune.MOTOR_ACCEL_PER_COUNT
      self.motor_accel_request = pt_cp.vl["DriverTorqueRequest"]["DriverTorqueRequest"] * frogpilot_gm_tune.MOTOR_ACCEL_PER_COUNT
      self.pedal_position = pt_cp.vl["AcceleratorPedal2"]["AcceleratorPedal2"] / 254

    # Equinox custom: gear and engine speed for the HUD
    if self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC:
      self.equinox_ret = custom.EquinoxCarState.new_message()
      self.equinox_ret.equinoxMainPaused = self.equinox_main_paused
      self.equinox_ret.equinoxGear = int(pt_cp.vl["ECMPRDNL2"]["EquinoxGear"])
      self.equinox_ret.equinoxGearTarget = int(pt_cp.vl["ECMPRDNL2"]["EquinoxGearTarget"])
      self.equinox_ret.equinoxEngineRpm = float(pt_cp.vl["ECMEngineStatus"]["EngineRPM"])
      self.equinox_ret.equinoxParkBrake = pt_cp.vl["BCMGeneralPlatformStatus"]["ParkBrakeSwActive"] == 1

      # Tire pressures for the HUD, kPa. The wheel speeds' time stands for now; 0 and 0xFF are not pressures.
      tires = pt_cp.vl["EquinoxTirePressure"]
      tires_ts = pt_cp.ts_nanos["EquinoxTirePressure"]["LFPressure"]
      now_ts = pt_cp.ts_nanos["EBCMWheelSpdRear"]["RLWheelSpd"]
      tires_fresh = tires_ts > 0 and now_ts - tires_ts < TIRE_PRESSURE_TIMEOUT_NS
      for wheel in ("LF", "RF", "LR", "RR"):
        pressure = tires[f"{wheel}Pressure"]
        known = tires_fresh and tires[f"{wheel}PressureInvalid"] == 0 and 0 < pressure < 1020
        setattr(self.equinox_ret, f"equinoxTirePressure{wheel}", pressure if known else 0.)

      self.equinox_ret.equinoxFuelCounter = int(pt_cp.vl["EquinoxFuelUsed"]["FuelCounter"])
      self.equinox_ret.equinoxFuelLevel = pt_cp.vl["EquinoxFuelLevel"]["FuelLevel"]

      # Fuel cut as the CAN has it now. Still to be held and timed (equinox_trip.EquinoxTrip).
      cut_ts = pt_cp.ts_nanos["ECMCruiseControl"]["EquinoxFuelCut"]
      cut_fresh = cut_ts > 0 and now_ts - cut_ts < FUEL_CUT_TIMEOUT_NS
      self.equinox_ret.equinoxFuelCut = cut_fresh and pt_cp.vl["ECMCruiseControl"]["EquinoxFuelCut"] != 0

      # Particulate filter, as the CAN has it now: 0 not seen, 1 off, 2 regenerating, and the soot if an OBD device
      # just asked for it (0 none, an empty filter 1). Still to be debounced and kept (equinox_dpf.EquinoxDpf).
      dpf_ts = pt_cp.ts_nanos["AcceleratorPedal"]["EquinoxDpfRegen"]
      dpf_fresh = dpf_ts > 0 and now_ts - dpf_ts < DPF_REGEN_TIMEOUT_NS
      self.equinox_ret.equinoxDpfRegen = 1 + int(pt_cp.vl["AcceleratorPedal"]["EquinoxDpfRegen"]) if dpf_fresh else 0
      answers = pt_cp.vl_all["EquinoxEngineDiag"]
      soot = [value for header, value in zip(answers["Header"], answers["Value"], strict=True) if header == DPF_SOOT_HEADER]
      self.equinox_ret.equinoxDpfSoot = max(int(soot[-1]), 1) if soot else 0

    return ret

  @staticmethod
  def get_can_parsers(CP):
    pt_messages = []
    if CP.networkLocation == NetworkLocation.fwdCamera:
      pt_messages += [
        ("ASCMLKASteeringCmd", float('nan')),
      ]

    # FrogPilot variables
    if CP.flags & GMFlags.HAS_PEDAL:
      pt_messages += [("GAS_SENSOR", 50)]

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
