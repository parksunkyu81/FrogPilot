import openpilot.cereal.messaging as messaging

from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.hardware import HARDWARE
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import ET, Alert, AlertCallbackType, AlertSize, AlertStatus, AudibleAlert, EngagementAlert, Events, \
                                                  ImmediateDisableAlert, NoEntryAlert, NormalPermanentAlert, Priority, StartupAlert, VisualAlert, \
                                                  process_not_running_alert, soft_disable_alert

from openpilot.frogpilot.common import frogpilot_variables
from openpilot.frogpilot.selfdrive.controls.lib import equinox_dpf

EventName = custom.FrogPilotOnroadEvent.OnroadEvent.EventName


# get event name from enum
FROGPILOT_EVENT_NAME = {v: k for k, v in EventName.schema.enumerants.items()}


class FrogPilotCombinedEvents(Events):
  def __init__(self, *event_lists: Events):
    self.event_lists = event_lists

  def contains(self, event_type: str) -> bool:
    return any(events.contains(event_type) for events in self.event_lists)

  def create_alerts(self, event_types: list[str], callback_args=None):
    alerts = [alert for events in self.event_lists for alert in events.create_alerts(event_types, callback_args)]

    # A lost pedal's alerts take the place of comma's for the same CAN error
    replacements = {f"canError/{alert.event_type}": alert for alert in alerts if alert.alert_type.startswith("pedalLost/")}

    # A crash's alerts take the place of comma's for the same process
    replacements |= {f"processNotRunning/{alert.event_type}": alert for alert in alerts if alert.alert_type.startswith("openpilotCrashed/")}

    # Each goes in the spot of the one it replaces, since the first of two equal alerts shows
    return [replacements.get(alert.alert_type, alert) for alert in alerts if alert not in replacements.values()]


class FrogPilotEvents(Events):
  def __init__(self):
    self.events: list[int] = []
    self.static_events: list[int] = []
    self.event_counters = dict.fromkeys(FROGPILOT_EVENTS.keys(), 0)

  def contains(self, event_type: str) -> bool:
    return any(event_type in FROGPILOT_EVENTS.get(e, {}) for e in self.events)

  def create_alerts(self, event_types: list[str], callback_args=None):
    if callback_args is None:
      callback_args = []

    ret = []
    for e in self.events:
      types = FROGPILOT_EVENTS[e].keys()
      for et in event_types:
        if et in types:
          alert = FROGPILOT_EVENTS[e][et]
          if not isinstance(alert, Alert):
            alert = alert(*callback_args)

          if DT_CTRL * (self.event_counters[e] + 1) >= alert.creation_delay:
            alert.alert_type = f"{FROGPILOT_EVENT_NAME[e]}/{et}"
            alert.event_type = et

            # A sound only starts when it changes, so holding this one would silence comma's sleep warning, which uses it too
            if e == EventName.cruiseStillOn and DT_CTRL * self.event_counters[e] >= frogpilot_variables.CRUISE_STILL_ON_CHIME_TIME:
              alert.audible_alert = AudibleAlert.none

            ret.append(alert)
    return ret

  def to_msg(self):
    ret = []
    for event_name in self.events:
      event = custom.FrogPilotOnroadEvent.OnroadEvent.new_message()
      event.name = event_name
      for event_type in FROGPILOT_EVENTS.get(event_name, {}):
        setattr(event, event_type, True)
      ret.append(event)
    return ret


def cruise_still_on_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  # Never over driver monitoring, whose first alerts are also LOW
  if sm["driverMonitoringState"].alertLevel == log.DriverMonitoringState.AlertLevel.none:
    priority = Priority.LOW
  else:
    priority = Priority.LOWER

  return Alert(
    "Steer Now",
    "openpilot Is Off, but Cruise Is Still On",
    AlertStatus.userPrompt, AlertSize.mid,
    priority, VisualAlert.steerRequired, AudibleAlert.prompt, .1)


# Equinox custom: in English here, shown in Korean by selfdrive/ui/equinox_alert_ko.py. The voices are Korean
KNOWN_CORNER, KNOWN_ALONE = 3, 4   # equinoxPlan.equinoxAtcPromptKind: a corner the car remembers, and the same without a navigation turn

# equinoxNavi.xTurnInfo
EQUINOX_SLOW_FOR = {
  1: ("the Left Turn", AudibleAlert.equinoxAtcSlowLeft),
  2: ("the Right Turn", AudibleAlert.equinoxAtcSlowRight),
  3: ("the Fork", AudibleAlert.equinoxAtcSlowFork),
  4: ("the Fork", AudibleAlert.equinoxAtcSlowFork),
  5: ("the Roundabout", AudibleAlert.equinoxAtcSlowRotary),
  6: ("the Toll Gate", AudibleAlert.equinoxAtcSlowToll),
  7: ("the U-Turn", AudibleAlert.equinoxAtcSlowUturn),
  8: ("the Destination", AudibleAlert.equinoxAtcSlowArrive),
}


def equinox_atc_prompt_alert(left: bool) -> AlertCallbackType:
  """Once before each navigation turn or fork (equinox_atc.AtcLaneGuide)."""
  side = "Left" if left else "Right"
  lane_voice, turn_voice, known_voice, known_short_voice = [getattr(AudibleAlert, f"equinoxAtc{name}") for name in (
    f"Lane{side}", f"Turn{side}", f"Known{side}", f"Known{side}Short")]

  def func(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
    plan = sm["equinoxPlan"]
    kind = plan.equinoxAtcPromptKind
    signal = CS.leftBlinker if left else CS.rightBlinker
    if kind in (KNOWN_CORNER, KNOWN_ALONE):
      text1, text2 = f"Remembered {side} Turn", "Get ready to turn" if signal or kind == KNOWN_ALONE else "Put on your turn signal"
      voice = known_short_voice if kind == KNOWN_ALONE else known_voice
    elif kind == 2:
      text1, text2, voice = f"Get Ready to Turn {side}", "Navigation: put on your turn signal", turn_voice
    else:
      text1, text2, voice = f"Move to the {side} Lane", plan.equinoxAtcPromptLine2, lane_voice
    return Alert(
      text1,
      text2,
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, voice if plan.equinoxAtcPromptVoice else AudibleAlert.none, .1)
  return func


def equinox_atc_slowdown_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return Alert(
    "Slowing for the Turn",
    f"Target {sm['equinoxPlan'].equinoxAtcTurnSlowdownKph} km/h",
    AlertStatus.normal, AlertSize.mid,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)


def equinox_atc_slow_voice_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  plan = sm["equinoxPlan"]
  name, voice = EQUINOX_SLOW_FOR.get(plan.equinoxAtcVoiceInfo, ("the Turn", AudibleAlert.none))
  return Alert(
    f"Slowing for {name}",
    f"Target {plan.equinoxAtcVoiceKph} km/h",
    AlertStatus.normal, AlertSize.mid,
    Priority.MID, VisualAlert.none, voice, 2.)


def equinox_notice(name: str, *args) -> Alert:
  """Not an event: selfdrived hands it to its alert manager. Of one name only the last one shows."""
  alert = Alert(*args)
  alert.alert_type = f"{name}/{ET.PERMANENT}"
  alert.event_type = ET.PERMANENT
  return alert


def equinox_navi_link_alert(state: str, turns: bool, cameras: bool) -> Alert:
  """state: what EquinoxNaviLink and EquinoxNaviCameras say (equinox_navi_link.py)."""
  if state in ("lost", "none"):
    stopped = " and ".join(what for what, on in (("turns", turns), ("cameras", cameras)) if on)
    return equinox_notice("equinoxNaviLink", "Phone Navigation Lost" if state == "lost" else "Phone Navigation Not Connected",
                          f"Slowing for {stopped} has stopped" if stopped and state == "lost" else f"No slowing for {stopped}" if stopped else "",
                          AlertStatus.userPrompt, AlertSize.mid if stopped else AlertSize.small,
                          Priority.LOW, VisualAlert.none, AudibleAlert.none, 5.)
  if state in ("no_cameras", "frozen"):
    return equinox_notice("equinoxNaviLink", "No Camera Data From the Phone" if state == "no_cameras" else "Phone Navigation Is Stuck",
                          "Once parked, restart the navigation app", AlertStatus.userPrompt, AlertSize.mid,
                          Priority.LOW, VisualAlert.none, AudibleAlert.none, 5.)
  text = {"back": "Phone Navigation Is Back", "linked": "Phone Navigation Connected", "cameras": "Camera Data Is Coming In"}[state]
  return equinox_notice("equinoxNaviLink", text, "", AlertStatus.normal, AlertSize.small, Priority.LOW, VisualAlert.none, AudibleAlert.none, 2.5)


def equinox_camera_brake_alert(limit_kph: int) -> Alert:
  """Lifting the pedal is not enough for the camera ahead (equinox_camera_brake.py)."""
  return equinox_notice("equinoxCameraBrake", "Brake for the Camera", f"Lifting the pedal is not enough for {limit_kph} km/h",
                        AlertStatus.userPrompt, AlertSize.mid, Priority.MID, VisualAlert.none, AudibleAlert.prompt, 3.)


def equinox_turning_alert(title: str) -> AlertCallbackType:
  def func(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
    remembered = sm["equinoxPlan"].equinoxAtcPromptKind in (KNOWN_CORNER, KNOWN_ALONE)
    return Alert(
      title,
      "Turn the wheel yourself" if CS.vEgo < CP.minSteerSpeed else "Remembered corner" if remembered else "",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)
  return func


def openpilot_crashed_alert(permanent: bool = False) -> AlertCallbackType:
  def func(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
    alert = process_not_running_alert(permanent)(CP, CS, sm, metric, soft_disable_time, personality)
    alert.alert_text_1 = "openpilot crashed"
    alert.alert_text_2 = 'When parked, post the "Error Log" in the FrogPilot Discord!'

    return alert
  return func


# Equinox custom: equinox_auto_switch.TELL -> the event
EQUINOX_SWITCHED = {
  ("places", "on"): EventName.equinoxBrakePlacesOn, ("places", "off"): EventName.equinoxBrakePlacesOff,
  ("turns", "on"): EventName.equinoxTurnMemoryOn, ("turns", "off"): EventName.equinoxTurnMemoryOff,
  ("cameras", "on"): EventName.equinoxCameraMemoryOn, ("cameras", "off"): EventName.equinoxCameraMemoryOff,
}

# Equinox custom: equinox_dpf.EquinoxDpfNotices -> the event
EQUINOX_DPF_EVENTS = {"start": EventName.equinoxDpfStart, "end": EventName.equinoxDpfEnd, "near": EventName.equinoxDpfNear}

FROGPILOT_EVENTS: dict[int, dict[str, Alert | AlertCallbackType]] = {
  EventName.bookmarkNotSaved: {
    ET.PERMANENT: NormalPermanentAlert("Bookmark Not Saved", '"Pause Drive Recording" is on', duration=3.),
  },

  EventName.cruiseStillOn: {
    ET.PERMANENT: cruise_still_on_alert,
  },

  EventName.dashcamCruiseOn: {
    ET.PERMANENT: NoEntryAlert("The car's cruise is on. You steer and brake.", alert_text_1="openpilot does not steer this car yet", keep_title=True),
  },

  # Equinox custom: navigation turns (equinox_atc.py)
  EventName.equinoxAtcPromptLeft: {
    ET.WARNING: equinox_atc_prompt_alert(True),
  },

  EventName.equinoxAtcPromptRight: {
    ET.WARNING: equinox_atc_prompt_alert(False),
  },

  EventName.equinoxAtcSlowVoice: {
    ET.WARNING: equinox_atc_slow_voice_alert,
  },

  EventName.equinoxAtcTurnSlowdown: {
    ET.WARNING: equinox_atc_slowdown_alert,
  },

  # Equinox custom: the setting Auto turned the remembered braking places on or back since the last drive (equinox_auto_switch.py)
  EventName.equinoxBrakePlacesOff: {
    ET.PERMANENT: Alert(
      "No Longer Slowing Early by Itself",
      "You pressed the gas against it too often",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },

  EventName.equinoxBrakePlacesOn: {
    ET.PERMANENT: Alert(
      "From Now On It Eases Off Early",
      "Where you often brake",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },

  # Equinox custom: ... and the remembered cameras and turns
  EventName.equinoxCameraMemoryOff: {
    ET.PERMANENT: Alert(
      "No Longer Using Remembered Cameras",
      "They did not match your navigation well",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },

  EventName.equinoxCameraMemoryOn: {
    ET.PERMANENT: Alert(
      "Slowing for Cameras Without the Phone",
      "Only for cameras you passed before",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },

  EventName.equinoxTurnMemoryOff: {
    ET.PERMANENT: Alert(
      "Turns Start as Before Again",
      "The remembered corners did not fit well",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },

  EventName.equinoxTurnMemoryOn: {
    ET.PERMANENT: Alert(
      "Turns Now Start Where You Turn",
      "At corners you often turn at",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },

  # Equinox custom: the steering goes off at 10 km/h and the wheel is turned (equinox_corner.py). No sound, the owner's choice
  EventName.equinoxHoldWheel: {
    ET.PERMANENT: Alert(
      "Slower Than This, Steering Turns Off",
      "Below 10 km/h, turn the wheel yourself",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.8),
  },

  # Equinox custom: the diesel particulate filter (equinox_dpf.py)
  EventName.equinoxDpfEnd: {
    ET.PERMANENT: Alert(
      "Exhaust Filter Cleaning Is Over",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.equinoxDpfEnd, 3.),
  },

  EventName.equinoxDpfNear: {
    ET.PERMANENT: Alert(
      "Exhaust Filter Cleaning Is Near",
      "Once it starts, keep the engine on until it ends",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 5.),
  },

  EventName.equinoxDpfStart: {
    ET.PERMANENT: Alert(
      f"Exhaust Filter Cleaning: About {equinox_dpf.minutes_left(0.)} Min",
      "Keep the engine on until it ends",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.equinoxDpfStart, 3.),
  },

  # Equinox custom: for a car that stands (equinox_longitudinal_planner.update_standing)
  EventName.equinoxGreenLight: {
    ET.PERMANENT: Alert(
      "Light Turned Green",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.MID, VisualAlert.none, AudibleAlert.equinoxGreenLight, 3.),
  },

  EventName.equinoxLeadDeparted: {
    ET.PERMANENT: Alert(
      "Lead Departed",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.equinoxLeadDeparted, 2.),
  },

  # Equinox custom
  EventName.equinoxLateralWaiting: {
    ET.PERMANENT: NormalPermanentAlert("Always On Lateral Isn't Active Yet", "Engage to start steering", priority=Priority.LOWEST),
  },

  # Equinox custom: in the bottom band, so that it does not cover the road ahead
  EventName.equinoxStandstillLaunchFailed: {
    ET.WARNING: Alert(
      "Auto Launch Failed: Press the Gas",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.MID, VisualAlert.none, AudibleAlert.promptRepeat, .1),
  },

  # Equinox custom: the car turns less than planned with all the force the steering has. MID: lane change and turn alerts are often up too
  EventName.equinoxSteerLimit: {
    ET.PERMANENT: Alert(
      "Take the Wheel",
      "Steering is at its limit",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.steerRequired, AudibleAlert.equinoxSteerRequired, 1.8),
  },

  # Equinox custom: stands in for comma's steerTempUnavailableSilent, spoken
  EventName.equinoxSteerRequired: {
    ET.WARNING: Alert(
      "Steering Assist Temporarily Unavailable",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.steerRequired, AudibleAlert.equinoxSteerRequired, 1.8),
  },

  # Equinox custom
  EventName.equinoxTurningLeft: {
    ET.WARNING: equinox_turning_alert("Turning Left"),
  },

  EventName.equinoxTurningRight: {
    ET.WARNING: equinox_turning_alert("Turning Right"),
  },

  EventName.openpilotCrashed: {
    ET.NO_ENTRY: openpilot_crashed_alert(),
    ET.PERMANENT: openpilot_crashed_alert(permanent=True),
    ET.SOFT_DISABLE: soft_disable_alert("openpilot crashed"),
  },

  EventName.pedalBrakeHold: {
    ET.NO_ENTRY: NoEntryAlert("Brake Hold Active"),
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
  },

  EventName.pedalFault: {
    ET.NO_ENTRY: NoEntryAlert("comma Pedal Fault: Check Connections"),
    ET.SOFT_DISABLE: soft_disable_alert("comma Pedal Fault: Check Connections"),
  },

  EventName.pedalLost: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("No Signal From comma Pedal"),
    ET.PERMANENT: Alert(
      "No Signal From comma Pedal: Check Plugs",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1., creation_delay=1.),
  },

  EventName.pedalMissing: {
    ET.PERMANENT: NormalPermanentAlert("No Signal From comma Pedal", "openpilot Unavailable This Drive"),
  },

  EventName.regenLimited: {
    ET.WARNING: Alert(
      "BRAKE!",
      "Not Enough Regen",
      AlertStatus.critical, AlertSize.full,
      Priority.HIGH, VisualAlert.fcw, AudibleAlert.warningSoft, 1., creation_delay=frogpilot_variables.REGEN_LIMITED_DELAY),
  },

  EventName.steeringOnly: {
    ET.PERMANENT: StartupAlert("openpilot only steers", "The car's cruise holds its speed. Brake for slower cars."),
  },
}


if HARDWARE.get_device_type() == "mici":
  FROGPILOT_EVENTS.update({
    EventName.pedalFault: {
      ET.NO_ENTRY: NoEntryAlert("comma Pedal Fault"),
      ET.SOFT_DISABLE: soft_disable_alert("comma Pedal Fault"),
    },
  })
