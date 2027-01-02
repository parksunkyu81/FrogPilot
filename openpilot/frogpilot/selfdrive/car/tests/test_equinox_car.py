"""Equinox custom: what makes the 2020 Equinox with a comma pedal different from OPGM's pedal cars, which are all electric."""
import json

from unittest import mock

import openpilot.cereal.messaging as messaging

from opendbc.car.gm.fingerprints import FALLBACK_FINGERPRINTS
from opendbc.car.gm.values import CAR, GMFlags, GMSafetyFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_INITIAL, VCruiseHelper
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_switch
from openpilot.frogpilot.selfdrive.selfdrived.frogpilot_events import FROGPILOT_EVENT_NAME
from openpilot.opgm.selfdrive.car.tests.test_gm import PEDAL_COMMAND_ADDRESS, GMCar, decode, fingerprinted_car, sent_to
from openpilot.opgm.selfdrive.car.tests.test_gm_cruise import gm_params

EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter

DRIVING = {"accel": 1., "enabled": True, "long_active": True}


def equinox(v_ego=15.):
  equinox_car = GMCar(CAR.CHEVROLET_EQUINOX_CC, pedal=True)
  equinox_car.v_ego = v_ego
  return equinox_car


def pedal(equinox_car, frames, **controls):
  sent = [decode(message) for message in sent_to(equinox_car.run(frames, **{**DRIVING, **controls}), PEDAL_COMMAND_ADDRESS)]
  return [values["GAS_COMMAND"] if values["ENABLE"] else 0. for values in sent]


class TestEquinoxParams(OpenpilotTestCase):
  def test_recognized(self):
    (fingerprint,) = [f for f in FALLBACK_FINGERPRINTS[CAR.CHEVROLET_EQUINOX_CC] if 512 in f]
    assert fingerprinted_car(fingerprint) == CAR.CHEVROLET_EQUINOX_CC

  def test_params(self):
    CP = gm_params(CAR.CHEVROLET_EQUINOX_CC, pedal=True)
    assert CP.flags & GMFlags.PEDAL_LONG and CP.openpilotLongitudinalControl and not CP.pcmCruise and not CP.dashcamOnly
    assert CP.safetyConfigs[0].safetyParam == GMSafetyFlags.GAS_INTERCEPTOR | GMSafetyFlags.HW_CAM | GMSafetyFlags.NO_ACC
    assert list(CP.longitudinalTuning.kiBP) == [0., 3., 6., 35.]
    assert abs(CP.steerActuatorDelay - 0.1) < 1e-6

  @parameterized.expand([(0., 40, 20), (0., 50, 50), (35., 40, 35)])
  def test_set_speed_when_engaging(self, kph, setting, expected):
    helper = VCruiseHelper(gm_params(CAR.CHEVROLET_EQUINOX_CC, pedal=True))
    helper.initialize_v_cruise(car.CarState(vEgo=kph * CV.KPH_TO_MS), setting)
    assert helper.v_cruise_kph == expected

  def test_set_speed_of_other_cars(self):
    helper = VCruiseHelper(gm_params(CAR.CHEVROLET_BOLT_CC, pedal=True))
    helper.initialize_v_cruise(car.CarState(), V_CRUISE_INITIAL)
    assert helper.v_cruise_kph == V_CRUISE_INITIAL


class TestEquinoxCarState(OpenpilotTestCase):
  def test_main_only_pauses_the_pedal(self):
    equinox_car = equinox()
    for main in (0, 1, 0):
      equinox_car.set_signals("ECMEngineStatus", CruiseMainOn=main)
      assert equinox_car.read().cruiseState.available
      assert equinox_car.CI.CS.equinox_ret.equinoxMainPaused == bool(main)

  def test_auto_hold_is_not_the_park_brake(self):
    equinox_car = equinox()
    wheels = ("EBCMWheelSpdFront", ("FLWheelSpd", "FRWheelSpd")), ("EBCMWheelSpdRear", ("RLWheelSpd", "RRWheelSpd"))

    def read(kph, brake):
      for message, names in wheels:
        equinox_car.set_signals(message, **dict.fromkeys(names, kph))
      equinox_car.set_signals("BCMGeneralPlatformStatus", ParkBrakeSwActive=brake)
      return equinox_car.read().parkingBrake

    equinox_car.CI.CS.equinox_park_brake_prev = True            # as it is before the first message
    assert read(0., 1)                                          # on since before the start
    assert not read(0., 0)
    assert not read(0., 1) and not read(20., 1)                 # came on at a stop, and the pedal lifts it
    assert equinox_car.CI.CS.equinox_ret.equinoxParkBrake       # the HUD still sees it
    assert not read(20., 0)
    assert read(20., 1)                                         # pulled while driving

  def test_can_valid_without_the_hud_messages(self):
    """Only what the HUD shows may be missing, and no message of an electric car is waited for."""
    equinox_car = equinox()
    names = {state.name for parser in equinox_car.CI.can_parsers.values() for state in parser.message_states.values()}
    assert not names & {"EVDriveMode", "MotorTorque", "DriverTorqueRequest", "EBCMRegenPaddle"}

    hud = ("EquinoxTirePressure", "EquinoxFuelUsed", "EquinoxFuelLevel", "AcceleratorPedal", "EquinoxEngineDiag")
    frames = equinox_car.bus_frames
    left_out = {equinox_car.packer.make_can_msg(name, 0, {})[0] for name in hud}
    equinox_car.bus_frames = lambda: [frame for frame in frames() if frame[0] not in left_out]
    for _ in range(300):
      CS = equinox_car.read()
    assert CS.canValid

  def test_hud_values(self):
    equinox_car = equinox()
    equinox_car.set_signals("ECMEngineStatus", EngineRPM=1500)
    equinox_car.set_signals("ECMPRDNL2", EquinoxGear=4)
    equinox_car.set_signals("EquinoxTirePressure", LFPressure=240)
    for _ in range(3):
      equinox_car.read()
    ret = equinox_car.CI.CS.equinox_ret
    assert ret.equinoxEngineRpm == 1500. and ret.equinoxGear == 4 and ret.equinoxTirePressureLF == 240.


class TestEquinoxPedal(OpenpilotTestCase):
  def test_presses_and_lets_go(self):
    equinox_car = equinox()
    assert pedal(equinox_car, 100)[-1] > 0.
    assert equinox_car.actuators_output.gas > 0.                # for the HUD and controlsd
    assert pedal(equinox_car, 8, accel=-1.)[-1] == 0.
    assert not any(pedal(equinox(v_ego=0.), 100))

  @parameterized.expand([("ECMEngineStatus", {"BrakePressed": 1}), ("ECMEngineStatus", {"CruiseMainOn": 1}), ("GAS_SENSOR", {"STATE": 1})])
  def test_paused(self, message, signals):
    equinox_car = equinox()
    pedal(equinox_car, 100)
    equinox_car.set_signals(message, **signals)
    assert not any(pedal(equinox_car, 100))
    equinox_car.set_signals(message, **dict.fromkeys(signals, 0))
    back = pedal(equinox_car, 300)
    assert 0. == back[0] < back[-1]

  def test_never_over_the_pandas_limit(self):
    assert max(pedal(equinox(v_ego=35.), 1500, accel=2.)) <= 0.65 * 255. + 1.


def auto_notices(frame, selfdrived):
  names = [FROGPILOT_EVENT_NAME[e] for e in selfdrived.frogpilot_events.names]
  return [(frame, name) for name in names if "Places" in name or "Memory" in name]


class TestEquinoxEngagement(OpenpilotTestCase):
  def events(self, brake_pauses, CS, CS_prev):
    CP = gm_params(CAR.CHEVROLET_EQUINOX_CC, pedal=True)
    if brake_pauses:
      CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.BRAKE_PAUSES_LONG
    selfdrived = SelfdriveD(CP)
    selfdrived.CS_prev = car.CarState(**CS_prev).as_reader()
    selfdrived.initialized = True
    selfdrived.update_events(car.CarState(canValid=True, cruiseState={"available": True}, gearShifter=GearShifter.drive, **CS).as_reader())
    return selfdrived.events

  @parameterized.expand([(0., False), (20., False), (20., True)])
  def test_the_brake_only_pauses(self, v_ego, held):
    CS = {"brakePressed": True, "vEgo": v_ego, "standstill": v_ego == 0.}
    events = self.events(True, CS, {"brakePressed": held})
    assert EventName.pedalPressed not in events.names
    assert events.contains(ET.OVERRIDE_LONGITUDINAL) and not events.contains(ET.USER_DISABLE)

  def test_told_once_what_auto_changed(self):
    TELL = equinox_auto_switch.TELL
    for bits, name in ((TELL["places", "on"], "equinoxBrakePlacesOn"), (TELL["places", "off"], "equinoxBrakePlacesOff"),
                       (TELL["turns", "on"], "equinoxTurnMemoryOn"), (TELL["cameras", "off"], "equinoxCameraMemoryOff"), (0, None)):
      with mock.patch.object(equinox_auto_switch, "to_tell", return_value=bits):
        selfdrived = SelfdriveD(gm_params(CAR.CHEVROLET_EQUINOX_CC, pedal=True))
      selfdrived.initialized = True
      told = []
      for frame in (0, 790, 801, 802, 2000):
        selfdrived.sm.frame = frame
        selfdrived.update_events(car.CarState(canValid=True, gearShifter=GearShifter.drive).as_reader())
        told += auto_notices(frame, selfdrived)
      assert told == ([(801, name)] if name else []), name

  def test_two_changes_are_told_one_after_the_other(self):
    TELL = equinox_auto_switch.TELL
    with mock.patch.object(equinox_auto_switch, "to_tell", return_value=TELL["places", "off"] | TELL["turns", "on"]):
      selfdrived = SelfdriveD(gm_params(CAR.CHEVROLET_EQUINOX_CC, pedal=True))
    selfdrived.initialized = True
    told = []
    for frame in range(780, 1700):
      selfdrived.sm.frame = frame
      selfdrived.update_events(car.CarState(canValid=True, gearShifter=GearShifter.drive).as_reader())
      told += auto_notices(frame, selfdrived)
    assert told == [(800, "equinoxBrakePlacesOff"), (1500, "equinoxTurnMemoryOn")]

  def drive_with_navigation(self, model=CAR.CHEVROLET_EQUINOX_CC, seconds=1., toggles=None, plan=None, car_state=None, navi=None, silent_s=0., equinox=None):
    """What is shown, in order: (title, second line)."""
    selfdrived = SelfdriveD(gm_params(model, pedal=True))
    selfdrived.initialized = True
    sm = selfdrived.sm
    selfdrived.personality = 1
    for service in ("carControl", "controlsState", "equinoxCarState", "equinoxModel", "equinoxNavi", "equinoxPlan", "frogpilotToggles"):
      sm.data[service] = getattr(messaging.new_message(service), service)
      sm.alive[service] = True
    sm["carControl"].longActive = True
    sm["frogpilotToggles"].toggles = json.dumps({"equinox_nda": True, "equinox_atc": 2, "equinox_camera": True, **(toggles or {})})
    for key, value in (plan or {}).items():
      setattr(sm["equinoxPlan"], key, value)
    for key, value in (equinox or {}).items():
      setattr(sm["equinoxCarState"], key, value)
    for key, value in (navi or {}).items():
      setattr(sm["equinoxNavi"], key, value)
    CS = car.CarState(**{"canValid": True, "gearShifter": GearShifter.drive, "vEgo": 14., "vEgoCluster": 14., **(car_state or {})}).as_reader()
    shown = []
    with mock.patch.object(selfdrived.AM, "add_many", side_effect=lambda frame, alerts: shown.extend(
        (a.alert_text_1, a.alert_text_2) for a in alerts if (a.alert_text_1, a.alert_text_2) not in shown)):
      for frame in range(round(seconds * 100)):
        sm.frame, now = frame, 1000. + frame / 100.
        sm.updated["frogpilotToggles"] = frame == 0
        sm.recv_time["equinoxNavi"] = now
        sm["equinoxNavi"].lastPacketAgeS = max(0., now - 1000. - silent_s) if silent_s else 0.
        with mock.patch("openpilot.selfdrive.selfdrived.selfdrived.time.monotonic", return_value=now):
          selfdrived.update_events(CS)
          selfdrived.state_machine.current_alert_types = [ET.PERMANENT, ET.WARNING]
          selfdrived.update_alerts(CS)
    return shown

  def test_the_navigation_is_told(self):
    prompt = {"equinoxAtcPrompt": 1, "equinoxAtcPromptLine2": "Navigation: move over yourself"}
    for plan, signal, want in (
        (prompt, False, ("Move to the Left Lane", "Navigation: move over yourself")),
        ({"equinoxAtcPrompt": 2, "equinoxAtcPromptKind": 2}, False, ("Get Ready to Turn Right", "Navigation: put on your turn signal")),
        ({"equinoxAtcPrompt": 1, "equinoxAtcPromptKind": 3}, False, ("Remembered Left Turn", "Put on your turn signal")),
        ({"equinoxAtcPrompt": 1, "equinoxAtcPromptKind": 3}, True, ("Remembered Left Turn", "Get ready to turn")),
        ({"equinoxAtcTurnSlowdownKph": 20}, False, ("Slowing for the Turn", "Target 20 km/h")),
        ({"equinoxAtcVoiceInfo": 4, "equinoxAtcVoiceKph": 60}, False, ("Slowing for the Fork", "Target 60 km/h"))):
      assert want in self.drive_with_navigation(seconds=.1, plan=plan, car_state={"leftBlinker": signal}), plan

  def test_told_at_a_standstill_and_about_the_filter(self):
    for plan, want in (({"equinoxGreenLight": True}, "Light Turned Green"), ({"equinoxLeadDeparted": True}, "Lead Departed")):
      assert want in [title for title, _ in self.drive_with_navigation(seconds=.1, plan=plan)]
      assert want not in [title for title, _ in self.drive_with_navigation(CAR.CHEVROLET_BOLT_CC, seconds=.1, plan=plan)]
    full = {"equinoxDpfRegen": 1, "equinoxDpfSoot": 95}
    assert "Exhaust Filter Cleaning Is Near" in [title for title, _ in self.drive_with_navigation(seconds=9., equinox=full)]

  def test_the_quiet_steering_warning_is_spoken(self):
    for model, voice in ((CAR.CHEVROLET_EQUINOX_CC, True), (CAR.CHEVROLET_BOLT_CC, False)):
      selfdrived = SelfdriveD(gm_params(model, pedal=True))
      selfdrived.initialized = True
      selfdrived.car_events = mock.Mock()
      selfdrived.car_events.update.return_value.to_msg.return_value = [log.OnroadEvent(name=EventName.steerTempUnavailableSilent)]
      selfdrived.update_events(car.CarState(canValid=True, gearShifter=GearShifter.drive).as_reader())
      spoken = "equinoxSteerRequired" in [FROGPILOT_EVENT_NAME[e] for e in selfdrived.frogpilot_events.names]
      assert (spoken, EventName.steerTempUnavailableSilent in selfdrived.events.names) == (voice, not voice)

  def test_told_that_the_phone_was_lost(self):
    shown = self.drive_with_navigation(seconds=60., silent_s=2.)
    assert ("Phone Navigation Lost", "Slowing for turns and cameras has stopped") in shown
    assert not [s for s in self.drive_with_navigation(seconds=60., silent_s=2., toggles={"equinox_nda": False}) if "Phone" in s[0]]
    assert not [s for s in self.drive_with_navigation(CAR.CHEVROLET_BOLT_CC, seconds=60., silent_s=2.) if "Phone" in s[0]]

  def test_told_to_brake_for_a_camera(self):
    plan = {"equinoxSpeedSource": 1, "equinoxSpeedLimitKph": 30, "equinoxSpeedLeftDist": 60.}
    brake = ("Brake for the Camera", "Lifting the pedal is not enough for 30 km/h")
    assert brake in self.drive_with_navigation(seconds=2., plan=plan)
    assert brake not in self.drive_with_navigation(seconds=2., plan=plan, toggles={"equinox_camera": False})
    assert brake not in self.drive_with_navigation(seconds=2., plan=plan, car_state={"brakePressed": True})

  def steering_events(self, model, seconds=.1, car_state=None, torque=0., planned=0., held=0., desire=0):
    selfdrived = SelfdriveD(gm_params(model, pedal=True))
    selfdrived.initialized = True
    sm = selfdrived.sm
    sm.alive["equinoxModel"] = True
    for service in ("carControl", "controlsState", "equinoxModel"):
      sm.data[service] = getattr(messaging.new_message(service), service)
    sm["carControl"].latActive = True
    sm["carControl"].actuators.torque = torque
    sm["controlsState"].desiredCurvature, sm["controlsState"].curvature = planned, held
    sm["equinoxModel"].equinoxTurnDirection = desire
    CS = car.CarState(**{"canValid": True, "gearShifter": GearShifter.drive, **(car_state or {})}).as_reader()
    for frame in range(round(seconds * 100)):
      sm.frame = frame + 1000
      selfdrived.update_events(CS)
    return [FROGPILOT_EVENT_NAME[e] for e in selfdrived.frogpilot_events.names], selfdrived.events.names

  def test_told_to_hold_the_wheel_before_the_steering_goes_off(self):
    slowing = {"vEgo": 12. / 3.6, "aEgo": -.8, "steeringAngleDeg": 120.}
    assert "equinoxHoldWheel" in self.steering_events(CAR.CHEVROLET_EQUINOX_CC, 1., slowing)[0]
    assert "equinoxHoldWheel" not in self.steering_events(CAR.CHEVROLET_EQUINOX_CC, 1., {**slowing, "steeringAngleDeg": 5.})[0]
    assert "equinoxHoldWheel" not in self.steering_events(CAR.CHEVROLET_BOLT_CC, 1., slowing)[0]

  def test_told_that_the_steering_is_at_its_limit(self):
    ramp = {"car_state": {"vEgo": 30. / 3.6}, "torque": -1., "planned": .035, "held": .0238}
    assert "equinoxSteerLimit" in self.steering_events(CAR.CHEVROLET_EQUINOX_CC, 1., **ramp)[0]
    assert "equinoxSteerLimit" not in self.steering_events(CAR.CHEVROLET_EQUINOX_CC, 1., **{**ramp, "torque": -.5})[0]

  def test_the_turn_is_shown_while_the_car_turns(self):
    left, right = int(log.Desire.turnLeft), int(log.Desire.turnRight)
    for desire, kph, wheel, shown in ((left, 20., 0., "equinoxTurningLeft"), (right, 20., 0., "equinoxTurningRight"), (left, 5., 60., "equinoxTurningLeft"),
                                      (left, 5., -60., None), (left, 0., 60., None), (0, 20., 60., None)):
      names, _ = self.steering_events(CAR.CHEVROLET_EQUINOX_CC, car_state={"vEgo": kph / 3.6, "steeringAngleDeg": wheel}, desire=desire)
      assert [n for n in names if "Turning" in n] == ([shown] if shown else []), (desire, kph, wheel)

  def test_no_notice_at_every_stop_that_the_steering_is_off(self):
    for model, shown in ((CAR.CHEVROLET_EQUINOX_CC, False), (CAR.CHEVROLET_BOLT_CC, True)):
      selfdrived = SelfdriveD(gm_params(model, pedal=True))
      selfdrived.initialized = True
      selfdrived.car_events = mock.Mock()
      selfdrived.car_events.update.return_value.to_msg.return_value = []
      with mock.patch.object(selfdrived.events, "add_from_msg", side_effect=lambda msgs: selfdrived.events.add(EventName.belowSteerSpeed)):
        selfdrived.update_events(car.CarState(canValid=True, gearShifter=GearShifter.drive).as_reader())
      assert (EventName.belowSteerSpeed in selfdrived.events.names) == shown

  def test_the_brake_disengages_without_the_flag(self):
    assert EventName.pedalPressed in self.events(False, {"brakePressed": True, "vEgo": 20.}, {}).names

  def test_drive_is_the_right_gear(self):
    events = self.events(True, {"vEgo": 20.}, {})
    assert EventName.wrongGear not in events.names and not events.contains(ET.OVERRIDE_LONGITUDINAL)


class TestEquinoxSteeringOnly(OpenpilotTestCase):
  def test_steers_without_being_engaged(self):
    equinox_car = equinox()
    loopback, torques = [], []
    for _ in range(300):
      equinox_car.nanos += 10_000_000
      equinox_car.CI.update([(equinox_car.nanos, equinox_car.bus_frames() + loopback)])
      CC = car.CarControl.new_message(latActive=True, actuators={"torque": 0.2})
      _, sends = equinox_car.CI.apply(CC.as_reader(), equinox_car.nanos)
      loopback = [(address, data, 128) for address, data, bus in sends if address == 0x180 and bus == 0]
      torques += [int.from_bytes(data[:2], "big") & 0x7FF for _, data, _ in loopback]
      assert not any(address == PEDAL_COMMAND_ADDRESS and any(data[:4]) for address, data, _ in sends)
    assert torques[0] == 0 and torques[-1] == round(0.2 * equinox_car.CI.CC.params.STEER_MAX)
