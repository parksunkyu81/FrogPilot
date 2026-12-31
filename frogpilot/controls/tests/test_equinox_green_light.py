"""The green light voice ("출발하세요") at a standstill, and its silence with a turn signal on (frogpilot_events.py)"""
import types

from cereal import car, custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.selfdrived.events import FrogPilotEventName

from openpilot.frogpilot.controls.lib.frogpilot_events import FrogPilotEvents

RED, GREEN = 0., 8.  # m/s the model plans
SECOND = round(1 / DT_MDL)


def spoken(steps, equinox_pedal=True):
  """steps: (seconds, model speed, left signal, right signal) -> frames with the green light event, per step"""
  cem = types.SimpleNamespace(stop_light_detected=False)
  planner = types.SimpleNamespace(frogpilot_vcruise=types.SimpleNamespace(forcing_stop=False, slc=types.SimpleNamespace(speed_limit_changed_timer=0)),
                                  frogpilot_following=types.SimpleNamespace(equinox_launch=types.SimpleNamespace(standstill_go=False, shadow=types.SimpleNamespace(would_go=False))),
                                  frogpilot_cem=cem, lead_one=types.SimpleNamespace(status=False, modelProb=0., dRel=0., vLead=0.), lead_relevant=False,
                                  params=types.SimpleNamespace(get=lambda key: None))
  toggles = types.SimpleNamespace(current_holiday_theme="stock", equinox_lane_change=False, equinox_pedal=equinox_pedal, green_light_alert=True,
                                  lead_departing_alert=False, nnff=False, random_events=False, speed_limit_changed_alert=False)
  tracker = FrogPilotEvents(planner, None)
  tracker.equinox_auto_switched = []
  model = log.ModelDataV2.new_message()
  model.velocity.t = [0., 10.]
  counts = []
  for seconds, speed, left, right in steps:
    model.velocity.x = [speed, speed]
    cem.stop_light_detected = speed == RED
    count = 0
    for _ in range(round(seconds * SECOND)):
      tracker.update(False, {
        "carControl": car.CarControl.new_message(),
        "carState": car.CarState.new_message(gearShifter="drive", standstill=True, leftBlinker=left, rightBlinker=right),
        "controlsState": log.ControlsState.new_message(),
        "frogpilotCarState": custom.FrogPilotCarState.new_message(),
        "frogpilotModelV2": custom.FrogPilotModelDataV2.new_message(),
        "frogpilotSelfdriveState": custom.FrogPilotSelfdriveState.new_message(),
        "modelV2": model,
        "selfdriveState": log.SelfdriveState.new_message(),
      }, toggles)
      count += bool({FrogPilotEventName.equinoxGreenLight, FrogPilotEventName.greenLight} & set(tracker.events.names))
    counts.append(count)
  return counts


def test_speaks_without_a_signal():
  red, green = spoken([(2, RED, False, False), (2, GREEN, False, False)])
  assert red == 0 and green > SECOND


def test_quiet_with_either_signal():
  assert spoken([(2, RED, True, False), (3, GREEN, True, False)]) == [0, 0]
  assert spoken([(2, RED, False, True), (3, GREEN, False, True)]) == [0, 0]


def test_signal_off_during_the_green_brings_no_late_voice():
  assert spoken([(2, RED, True, False), (2, GREEN, True, False), (3, GREEN, False, False)]) == [0, 0, 0]


def test_next_green_speaks_again():
  counts = spoken([(2, RED, True, False), (2, GREEN, True, False), (2, RED, False, False), (2, GREEN, False, False)])
  assert counts[:3] == [0, 0, 0] and counts[3] > SECOND


def test_signal_only_during_the_red():
  assert spoken([(2, RED, True, False), (2, RED, False, False), (2, GREEN, False, False)])[2] > SECOND


def test_stock_chime_unchanged():
  assert spoken([(2, RED, True, False), (2, GREEN, True, False)], equinox_pedal=False)[1] > SECOND
