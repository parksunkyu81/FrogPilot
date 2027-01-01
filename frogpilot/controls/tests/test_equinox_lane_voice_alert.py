"""The voices of the lane guide's alerts (events.equinox_atc_prompt_alert) and their files."""
import wave
from types import SimpleNamespace

import pytest

from cereal import custom
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.selfdrived.events import equinox_atc_prompt_alert, equinox_turning_alert
from openpilot.selfdrive.ui.soundd import EQUINOX_VOICES, SAMPLE_RATE, sound_list

Audible = custom.FrogPilotSelfdriveState.AudibleAlert


@pytest.mark.parametrize("left", [False, True])
@pytest.mark.parametrize("kind", [0, 1, 2, 3, 4])
def test_every_lane_prompt_has_the_same_voice(left, kind):
  sounds = {False: (Audible.equinoxAtcLaneRight, Audible.equinoxAtcTurnRight, Audible.equinoxAtcKnownRight, Audible.equinoxAtcKnownRightShort),
            True: (Audible.equinoxAtcLaneLeft, Audible.equinoxAtcTurnLeft, Audible.equinoxAtcKnownLeft, Audible.equinoxAtcKnownLeftShort)}[left]
  CS = SimpleNamespace(leftBlinker=False, rightBlinker=False)
  for voice in (True, False):
    plan = custom.FrogPilotPlan.new_message(equinoxAtcPromptKind=kind, equinoxAtcPromptVoice=voice)
    alert = equinox_atc_prompt_alert(left)(None, CS, {"frogpilotPlan": plan}, True, 0, None, None)
    assert alert.audible_alert == (sounds[max(0, kind - 1)] if voice else Audible.none)


def test_the_voice_files():
  for sound in (Audible.equinoxAtcLaneLeft, Audible.equinoxAtcLaneRight, Audible.equinoxAtcKnownLeft, Audible.equinoxAtcKnownRight,
                Audible.equinoxAtcKnownLeftShort, Audible.equinoxAtcKnownRightShort):
    assert sound in EQUINOX_VOICES
    with wave.open(f"{BASEDIR}/selfdrive/assets/sounds/{sound_list[sound][0]}") as f:
      assert (f.getnchannels(), f.getsampwidth(), f.getframerate()) == (1, 2, SAMPLE_RATE) and 1. < f.getnframes() / SAMPLE_RATE < 3.5


@pytest.mark.parametrize("left", [False, True])
def test_a_remembered_corner_is_named(left):
  def text(alert, kind, blinker=False, v=8.):
    CS = SimpleNamespace(leftBlinker=blinker and left, rightBlinker=blinker and not left, vEgo=v)
    plan = custom.FrogPilotPlan.new_message(equinoxAtcPromptKind=kind, equinoxAtcPromptVoice=True)
    a = alert(left)(None, CS, {"frogpilotPlan": plan}, True, 0, None, None)
    return a.alert_text_1, a.alert_text_2
  way = "좌회전" if left else "우회전"
  assert text(equinox_atc_prompt_alert, 3) == (f"저장된 {way}", "깜빡이를 켜 주세요")
  assert text(equinox_atc_prompt_alert, 3, blinker=True) == (f"저장된 {way}", "회전 준비")
  assert text(equinox_atc_prompt_alert, 4) == (f"저장된 {way}", "회전 준비") and text(equinox_turning_alert, 4) == (f"{way} 중", "저장된 회전")
  assert text(equinox_atc_prompt_alert, 2) == (f"{way} 준비", "내비 안내 · 깜빡이를 켜 주세요")
  assert text(equinox_turning_alert, 3) == (f"{way} 중", "저장된 회전") and text(equinox_turning_alert, 2) == (f"{way} 중", "")
  assert text(equinox_turning_alert, 3, v=2.) == (f"{way} 중", "직접 돌려 주세요")
