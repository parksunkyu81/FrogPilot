"""Equinox custom: steering that stays on while openpilot is not engaged (equinox_always_on_lateral.py)."""
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.frogpilot.selfdrive.car.equinox_always_on_lateral import EquinoxAlwaysOnLateral, is_monitored, lateral_active
from openpilot.frogpilot.selfdrive.selfdrived.frogpilot_events import EventName as FrogPilotEventName, FrogPilotEvents
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter
SafetyModel = car.CarParams.SafetyModel


class SubMaster(dict):
  alive: dict[str, bool]


class Drive:
  def __init__(self):
    self.lateral = EquinoxAlwaysOnLateral()

  def step(self, *, engaged=False, setting_on=True, pause_speed=0., events=(), frogpilot_events=(), selfdrived_alive=True,
           rx_invalid=None, **car_state):
    CS = car.CarState.new_message(**{"canValid": True, "gearShifter": GearShifter.drive, "vEgo": 20., **car_state})
    event_lists = Events(), FrogPilotEvents()
    for event_list, names in zip(event_lists, (events, frogpilot_events), strict=True):
      for name in names:
        event_list.add(name)
    sm = SubMaster(
      carControl=car.CarControl.new_message(enabled=engaged), onroadEvents=event_lists[0].to_msg(),
      frogpilotOnroadEvents=custom.FrogPilotOnroadEvent.new_message(events=event_lists[1].to_msg()),
      pandaStates=[log.PandaState.new_message(safetyModel=rx_invalid or SafetyModel.gm, safetyRxChecksInvalid=rx_invalid is not None)],
    )
    sm.alive = {"selfdriveState": selfdrived_alive}
    self.lateral.update(CS, sm, SafetyModel.gm, setting_on, pause_speed)
    return self.lateral


class TestEquinoxAlwaysOnLateral(OpenpilotTestCase):
  def test_on_from_the_first_valid_message(self):
    drive = Drive()
    assert not drive.step(canValid=False).active
    lateral = drive.step()
    assert lateral.active and lateral.allowed and not lateral.waiting

  def test_waits_for_the_driver_after_can_was_lost(self):
    drive = Drive()
    drive.step()
    lateral = drive.step(canValid=False)
    assert not lateral.active and not lateral.allowed
    lateral = drive.step()
    assert not lateral.active and lateral.waiting
    lateral = drive.step(engaged=True)
    assert lateral.active and not lateral.waiting
    assert drive.step().active

  def test_setting_off(self):
    drive = Drive()
    lateral = drive.step(setting_on=False)
    assert not lateral.active and not lateral.allowed
    lateral = drive.step(setting_on=False, engaged=True)
    assert not lateral.active and lateral.allowed        # openpilot's own steering still works

  @parameterized.expand([
    ({"gearShifter": GearShifter.reverse},), ({"gearShifter": GearShifter.park},), ({"gearShifter": GearShifter.neutral},),
    ({"events": [EventName.tooDistracted]},), ({"events": [EventName.calibrationInvalid]},), ({"events": [EventName.controlsMismatch]},),
    ({"frogpilot_events": [FrogPilotEventName.openpilotCrashed]},), ({"selfdrived_alive": False},), ({"rx_invalid": SafetyModel.gm},),
  ])
  def test_pauses(self, condition):
    drive = Drive()
    assert drive.step().active
    assert not drive.step(**condition).active
    assert drive.step().active

  @parameterized.expand([({"events": [EventName.pedalPressed]},), ({"events": [EventName.doorOpen]},), ({"rx_invalid": SafetyModel.elm327},),
                         ({"brakePressed": True},), ({"gasPressed": True},)])
  def test_keeps_steering(self, condition):
    drive = Drive()
    drive.step()
    assert drive.step(**condition).active == (condition.get("events") != [EventName.doorOpen])

  def test_brake_pause_speed(self):
    drive = Drive()
    for v_ego, standstill, active in ((15., False, True), (5., False, False), (0., True, True)):
      assert drive.step(pause_speed=10., brakePressed=True, vEgo=v_ego, standstill=standstill).active == active
    assert drive.step(pause_speed=10., vEgo=5.).active

  def test_steering_disengage(self):
    drive = Drive()
    assert drive.step(engaged=True, steeringDisengage=True).active
    assert not drive.step().active
    assert drive.step(engaged=True).active

  @parameterized.expand([(False, False, True, False), (True, False, True, True), (True, False, False, False), (False, True, False, True)])
  def test_lateral_active(self, allowed, active, openpilot_active, expected):
    state = custom.EquinoxCarState.new_message(equinoxLateralAllowed=allowed, equinoxLateralActive=active)
    assert lateral_active(state, openpilot_active) == expected

  def test_monitored_until_a_lockout(self):
    state = custom.EquinoxCarState.new_message(equinoxLateralAllowed=True)
    assert is_monitored(state, GearShifter.drive, lockout=False)
    assert not is_monitored(state, GearShifter.drive, lockout=True) and not is_monitored(state, GearShifter.park, lockout=False)
    assert not is_monitored(custom.EquinoxCarState.new_message(), GearShifter.drive, lockout=False)

  def test_warnings_show_while_only_steering(self):
    machine = StateMachine()
    for active in (False, True):
      assert machine.update(Events(), active) == (False, False)
      assert (ET.WARNING in machine.current_alert_types) == active
