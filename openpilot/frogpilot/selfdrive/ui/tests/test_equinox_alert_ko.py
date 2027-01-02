"""Equinox custom: every alert has Korean letters on the screen (equinox_alert_ko.py), and every voice its file (soundd.py)"""
import re
import wave

from types import SimpleNamespace as N
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.gm.values import CAR as GM
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.selfdrived.events import EVENTS, Alert, AudibleAlert, EventName, ET
from openpilot.selfdrive.ui import soundd

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_atc
from openpilot.frogpilot.selfdrive.selfdrived import frogpilot_events as fe
from openpilot.frogpilot.selfdrive.ui import equinox_alert_ko as ko
from openpilot.frogpilot.system.equinox_map_draw import Font

# names, units, and what comes from elsewhere
AS_IT_IS = re.compile(r"(-?\d+ °C|[a-z_]*|modelV2.*)")
SERVICES = ("alertDebug", "cabinCameraState", "carControl", "deviceState", "driverMonitoringState", "equinoxPlan", "extrinsicsCalibration", "managerState",
            "modelV2", "realfastCarState", "vehicleParameters")


class Messages(dict):
  def __init__(self):
    super().__init__({service: getattr(messaging.new_message(service), service) for service in SERVICES})
    self["modelV2"].velocity.x = [1.]
    self["extrinsicsCalibration"].rpyCalib = [0., 0., 0.]
    self.data = {}


def made(alert, CP=None, CS=None, sm=None, personality="standard"):
  if isinstance(alert, Alert):
    return alert
  CP = CP or car.CarParams(carFingerprint=GM.CHEVROLET_EQUINOX_CC, brand="gm")
  return alert(CP, CS or car.CarState(gearShifter="drive"), sm or Messages(), True, 300, personality)


@mock.patch.dict("os.environ", {"REPLAY": "1"})      # the start-up alert shows the branch
def every_alert():
  return list(alerts())


def alerts():
  for table in (EVENTS, fe.FROGPILOT_EVENTS):
    for event in table.values():
      for alert in event.values():
        for CP in (car.CarParams(carFingerprint=GM.CHEVROLET_EQUINOX_CC, brand="gm"), car.CarParams(carFingerprint="MOCK", brand="honda")):
          yield made(alert, CP)
  for state in ("lost", "none", "no_cameras", "frozen", "back", "linked", "cameras"):
    for turns, cameras in ((True, True), (True, False), (False, True), (False, False)):
      yield fe.equinox_navi_link_alert(state, turns, cameras)
  yield fe.equinox_camera_brake_alert(50)
  for left in (True, False):
    for kind in range(5):
      for signal in (True, False):
        sm = Messages()
        sm["equinoxPlan"].equinoxAtcPromptKind = kind
        sm["equinoxPlan"].equinoxAtcPromptLine2 = equinox_atc.LINE2_AUTO
        CS = car.CarState(leftBlinker=signal, rightBlinker=signal, vEgo=8.)
        yield made(fe.equinox_atc_prompt_alert(left), CS=CS, sm=sm)
        for steers_from in (3., 9.):
          yield made(fe.equinox_turning_alert("Turning Left" if left else "Turning Right"), CP=car.CarParams(minSteerSpeed=steers_from), CS=CS, sm=sm)
  for info in range(1, 9):
    sm = Messages()
    sm["equinoxPlan"].equinoxAtcVoiceInfo = info
    yield made(fe.equinox_atc_slow_voice_alert, sm=sm)
  for personality in ("aggressive", "standard", "relaxed"):
    yield made(EVENTS[EventName.personalityChanged][ET.WARNING], personality=personality)


def test_every_alert_has_a_korean_text():
  texts = {text for alert in every_alert() for text in (alert.alert_text_1, alert.alert_text_2)}
  texts |= {getattr(equinox_atc, name) for name in dir(equinox_atc) if name.startswith("LINE2_") and isinstance(getattr(equinox_atc, name), str)}
  assert len(texts) > 200
  assert not [text for text in texts if ko.korean_text(text) == text and not AS_IT_IS.fullmatch(text)]


def test_every_entry_is_used():
  texts = {text for alert in every_alert() for text in (alert.alert_text_1, alert.alert_text_2)}
  own = list(ko.TEXTS)[list(ko.TEXTS).index("Move to the Left Lane"):]
  assert not [text for text in own if text not in texts and not any(text == getattr(equinox_atc, n) for n in dir(equinox_atc) if n.startswith("LINE2_"))]


def test_numbers_are_kept():
  assert ko.korean_text("Target 20 km/h") == "목표 속도 20 km/h" and ko.korean_text("Calibrating: 35%") == "카메라 보정 중: 35%"
  assert ko.korean_text("1 minute Left") == "1분 남음" and ko.korean_text("Remount Device (Pitch: 1.5°, Yaw: -2.0°)") == "장치를 다시 장착하세요 (상하: 1.5°, 좌우: -2.0°)"
  assert ko.korean_text("plannerd, radard") == "plannerd, radard"


def test_the_font_has_every_letter():
  with open(ko.FONT, "rb") as f:
    font = Font(f.read())
  assert not {letter for letter in ko.LETTERS if ord(letter) not in font.chars}


def test_only_in_a_korean_ui():
  for language, text in (("ko", "충돌 위험"), ("en", "Risk of Collision")):
    with mock.patch.object(ko, "multilang", N(language=language)):
      assert ko.alert_text("Risk of Collision") == text and ko.alert_text("") == ""


def test_the_lane_change_alerts_of_this_car_only():
  alert = EVENTS[EventName.preLaneChangeLeft][ET.WARNING]
  mine = made(alert)
  assert (ko.korean_text(mine.alert_text_1), ko.korean_text(mine.alert_text_2)) == ("좌측 차선으로", "차선을 변경합니다")
  assert made(alert, car.CarParams(carFingerprint="MOCK")).alert_text_1 == "Steer Left to Start Lane Change Once Safe"


@pytest.mark.parametrize("left", [False, True])
@pytest.mark.parametrize("kind", [0, 1, 2, 3, 4])
def test_the_voice_of_every_lane_prompt(left, kind):
  side = "Left" if left else "Right"
  for voice in (True, False):
    sm = {"equinoxPlan": custom.EquinoxPlan.new_message(equinoxAtcPromptKind=kind, equinoxAtcPromptVoice=voice)}
    name = (f"Lane{side}", f"Lane{side}", f"Turn{side}", f"Known{side}", f"Known{side}Short")[kind]
    assert made(fe.equinox_atc_prompt_alert(left), sm=sm).audible_alert == (getattr(AudibleAlert, f"equinoxAtc{name}") if voice else AudibleAlert.none)


def test_every_voice_has_a_file_and_an_alert():
  assert {v for k, v in AudibleAlert.schema.enumerants.items() if k.startswith("equinox")} == set(soundd.EQUINOX_VOICES)
  assert {alert.audible_alert for alert in every_alert()} | VOICED_PROMPTS >= set(soundd.EQUINOX_VOICES)
  for voice, filename in soundd.EQUINOX_VOICES.items():
    with wave.open(f"{BASEDIR}/openpilot/selfdrive/assets/sounds/{filename}") as f:
      assert (f.getnchannels(), f.getsampwidth(), f.getframerate()) == (1, 2, soundd.SAMPLE_RATE) and .5 < f.getnframes() / soundd.SAMPLE_RATE < 3.
    assert soundd.sound_list[voice] == (filename, 1, soundd.MAX_VOLUME)


VOICED_PROMPTS = {getattr(AudibleAlert, f"equinoxAtc{name}") for name in (
  "LaneLeft", "LaneRight", "TurnLeft", "TurnRight", "KnownLeft", "KnownRight", "KnownLeftShort", "KnownRightShort")}


def played(sound, alert, blocks):
  sound.update_alert(alert)
  return np.concatenate([sound.get_sound_data(4096) for _ in range(blocks)])


def test_a_voice_is_heard_once_to_its_end_and_loud_enough():
  sound, voice = soundd.Soundd(), AudibleAlert.equinoxGreenLight
  data = sound.loaded_sounds[voice]
  sound.current_volume = soundd.MIN_VOLUME
  heard = np.concatenate([played(sound, voice, 2), played(sound, AudibleAlert.none, 40)])     # the alert is gone before the voice ends
  assert np.allclose(heard[:len(data)], data * soundd.EQUINOX_VOICE_MIN_VOLUME) and not heard[len(data):].any()
  sound.update_alert(AudibleAlert.none)
  assert sound.current_alert == AudibleAlert.none
  sound.current_volume = 1.
  assert np.allclose(played(sound, voice, 1), data[:4096])
  sound.update_alert(AudibleAlert.warningSoft)                                                # a warning cuts it off
  assert sound.current_alert == AudibleAlert.warningSoft


def test_other_sounds_keep_their_volume():
  sound = soundd.Soundd()
  sound.current_volume = .2
  assert np.allclose(played(sound, AudibleAlert.prompt, 1), sound.loaded_sounds[AudibleAlert.prompt][:4096] * .2)


TestEquinoxAlertKo = pytest.collect(globals())
