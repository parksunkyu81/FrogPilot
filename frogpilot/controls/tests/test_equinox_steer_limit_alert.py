"""The voice at the steering limit is heard over the lane change alert (selfdrived's two alert managers, soundd's choice)."""
import wave

from cereal import car, custom, log
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.ui.soundd import EQUINOX_VOICES, SAMPLE_RATE, sound_list

Audible = custom.FrogPilotSelfdriveState.AudibleAlert
EventName = log.OnroadEvent.EventName
FrogPilotEventName = custom.FrogPilotOnroadEvent.EventName


def shown(frogpilot, event):
  events, am = Events(frogpilot=frogpilot), AlertManager()
  events.add(event)
  args = [car.CarParams.new_message(), car.CarState.new_message(), {}, True, 0, None]
  am.add_many(1, events.create_alerts([ET.PERMANENT, ET.WARNING], args + [None] if frogpilot else args))
  am.process_alerts(1, set())
  return am.current_alert


def test_heard_over_the_lane_change():
  limit, lane = shown(True, FrogPilotEventName.equinoxSteerLimit), shown(False, EventName.preLaneChangeRight)
  assert lane.alert_text_1 and limit.priority > lane.priority                       # hasPriorityAlert
  assert limit.alert_type == "equinoxSteerLimit/permanent" and limit.alert_text_1 == "핸들을 잡아주세요"
  assert limit.audible_alert == Audible.equinoxSteerRequired and limit.audible_alert in EQUINOX_VOICES


def test_the_voice_ends_before_the_alert():
  with wave.open(f"{BASEDIR}/selfdrive/assets/sounds/{sound_list[Audible.equinoxSteerRequired][0]}") as f:
    assert f.getframerate() == SAMPLE_RATE and f.getnframes() / SAMPLE_RATE < 1.8
