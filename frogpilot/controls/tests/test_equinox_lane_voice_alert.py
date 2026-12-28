"""The voices of the lane guide's alerts (events.equinox_atc_prompt_alert) and their files."""
import wave

import pytest

from cereal import custom
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.selfdrived.events import equinox_atc_prompt_alert
from openpilot.selfdrive.ui.soundd import EQUINOX_VOICES, SAMPLE_RATE, sound_list

Audible = custom.FrogPilotSelfdriveState.AudibleAlert


@pytest.mark.parametrize("left", [False, True])
@pytest.mark.parametrize("kind", [0, 1, 2])
def test_every_lane_prompt_has_the_same_voice(left, kind):
  sounds = {False: (Audible.equinoxAtcLaneRight, Audible.equinoxAtcTurnRight), True: (Audible.equinoxAtcLaneLeft, Audible.equinoxAtcTurnLeft)}[left]
  for voice in (True, False):
    plan = custom.FrogPilotPlan.new_message(equinoxAtcPromptKind=kind, equinoxAtcPromptVoice=voice)
    alert = equinox_atc_prompt_alert(left)(None, None, {"frogpilotPlan": plan}, True, 0, None, None)
    assert alert.audible_alert == (sounds[kind == 2] if voice else Audible.none)


def test_the_voice_files():
  for sound in (Audible.equinoxAtcLaneLeft, Audible.equinoxAtcLaneRight):
    assert sound in EQUINOX_VOICES
    with wave.open(f"{BASEDIR}/selfdrive/assets/sounds/{sound_list[sound][0]}") as f:
      assert (f.getnchannels(), f.getsampwidth(), f.getframerate()) == (1, 2, SAMPLE_RATE) and 1. < f.getnframes() / SAMPLE_RATE < 3.5
