"""The notice before a remembered place, from equinoxNavi through the planner to its words and its voice."""
import wave
from types import SimpleNamespace

import pytest

from cereal import custom
from openpilot.common.basedir import BASEDIR
from openpilot.frogpilot.controls.lib import equinox_atc as atc
from openpilot.selfdrive.selfdrived.events import equinox_atc_prompt_alert
from openpilot.selfdrive.ui.soundd import EQUINOX_VOICES, SAMPLE_RATE, sound_list

Audible = custom.FrogPilotSelfdriveState.AudibleAlert


class Messages(dict):
  recv_time = {"equinoxNavi": 1.}


@pytest.mark.parametrize("beside", [False, True])
def test_through_the_planner_to_the_alert(beside):
  """EquinoxAtc reads laneMemoryAhead, fills frogpilotPlan, and the alert has its words and voice."""
  line = lambda y: SimpleNamespace(y=[y] * 33)
  md = SimpleNamespace(laneLines=[line(y) for y in (-5.4, -1.8, 1.8, 5.4)], laneLineProbs=[.9] * 4, roadEdges=[line(-7.), line(7.)],
                       meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0))
  sm = Messages(equinoxNavi=SimpleNamespace(atcType="atc right", atcDesiredSpeed=0., atcTargetSpeed=0., xDistToTurn=220., xTurnInfo=2, laneMemoryAhead=2),
                carState=SimpleNamespace(leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=beside), modelV2=md,
                frogpilotModelV2=SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False))
  a, plan = atc.EquinoxAtc(), custom.FrogPilotPlan.new_message()
  a.update(sm, 1.1, 11., 0., True, SimpleNamespace(equinox_atc=2, equinox_lane_change=True))
  a.fill(plan)
  alert = equinox_atc_prompt_alert(False)(None, None, {"frogpilotPlan": plan}, True, 0, None, None)
  assert (plan.equinoxAtcPrompt, plan.equinoxAtcPromptKind) == (2, 3)
  assert alert.alert_text_1 == "우측으로 옮길 자리"
  assert alert.alert_text_2 == ("옆 차가 있어요 · 기다려 주세요" if beside else "깜빡이를 켜면 차가 옮깁니다")
  assert alert.audible_alert == (Audible.none if beside else Audible.equinoxAtcLaneRight)


@pytest.mark.parametrize("left", [False, True])
@pytest.mark.parametrize("kind", [0, 1, 2, 3])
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
