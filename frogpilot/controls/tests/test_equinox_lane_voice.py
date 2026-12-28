"""The lane guide (equinox_atc.AtcLaneGuide): one lane voice for each instruction, and never over "○○ 감속"."""
from types import SimpleNamespace

import pytest

from openpilot.frogpilot.controls.lib import equinox_atc as atc
from openpilot.frogpilot.controls.lib.equinox_desire import BLINKER_LEFT, BLINKER_RIGHT

DT = .05
LANE, TURN = atc.PROMPT_MANUAL, atc.PROMPT_TURN


def approach(guide, v=20., start=400., name="atc", other_voice=lambda d: False, blinker=lambda d: False, side=BLINKER_RIGHT):
  """Drives to the corner. Returns [(metres left, prompt, kind, voice asked)]."""
  way, out, d = "left" if side == BLINKER_LEFT else "right", [], start
  while d > 0.:
    on = blinker(d)
    prompt = guide.update(f"{name} {way}", d, v, on and side == BLINKER_LEFT, on and side == BLINKER_RIGHT,
                          turn_info=0 if name == "fork" else 1 if side == BLINKER_LEFT else 2, other_voice=other_voice(d))
    out.append((d, prompt, guide.kind, bool(prompt and guide.state["voice"])))
    d -= v * DT
  return out


def spoken(run):
  """The kinds that spoke, once for each time the voice was asked for anew."""
  return [k for (_, _, k, v), before in zip(run, [(0, 0, None, False), *run], strict=False) if v and not (before[3] and before[2] == k)]


@pytest.mark.parametrize("side", [BLINKER_LEFT, BLINKER_RIGHT])
def test_each_prompt_speaks_once(side):
  guide = atc.AtcLaneGuide()
  assert spoken(approach(guide, side=side)) == [LANE, TURN] and spoken(approach(guide, side=side)) == [LANE, TURN]      # the next instruction again


def test_the_lane_prompt_of_a_fork():
  fork = {"name": "fork", "v": 25.}
  assert spoken(approach(atc.AtcLaneGuide(), **fork)) == [LANE]
  run = approach(atc.AtcLaneGuide(), blinker=lambda d: d < 200., **fork)                  # on already: the box alone
  assert any(p and k == LANE for _, p, k, _ in run) and spoken(run) == []
  assert spoken(approach(atc.AtcLaneGuide(), blinker=lambda d: d < 120., **fork)) == [LANE]      # it answered the voice
  run = approach(atc.AtcLaneGuide(), other_voice=lambda d: d > 120., **fork)              # after the other voice
  assert spoken(run) == [LANE] and 118. < max(d for d, _, _, v in run if v) <= 120.


class Messages(dict):
  recv_time = {"equinoxNavi": 0.}


def slowing(slow_from, v=25., until=60.):
  """Through EquinoxAtc to a fork, slowing from slow_from metres. Returns when the lane voice and "○○ 감속" were asked for [s]."""
  line = lambda y: SimpleNamespace(y=[y] * 33)
  md = SimpleNamespace(laneLines=[line(y) for y in (-5.4, -1.8, 1.8, 5.4)], laneLineProbs=[.9] * 4, roadEdges=[line(-7.), line(7.)],
                       meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0))
  a, d, t, lane, slow, asked = atc.EquinoxAtc(), 400., 10., [], [], False
  while d > until:
    sm = Messages(equinoxNavi=SimpleNamespace(atcType="fork right", atcDesiredSpeed=60. if d <= slow_from else 0., atcTargetSpeed=40., atcTargetTurnInfo=2,
                                              atcTargetDist=d, xDistToTurn=d, xTurnInfo=0),
                  carState=SimpleNamespace(leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False), modelV2=md,
                  frogpilotModelV2=SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False))
    sm.recv_time = {"equinoxNavi": t}
    a.update(sm, t, v, 0., True, SimpleNamespace(equinox_atc=2, equinox_lane_change=True))
    a.finish_slowdown(True)
    speaks = bool(a.prompt) and a.lane_guide.state["voice"]
    lane += [t] if speaks and not asked else []
    slow += [t] if a.voice_info else []
    asked, t, d = speaks, t + DT, d - v * DT
  return lane, slow


def test_the_lane_voice_and_the_slowing_never_speak_over_each_other():
  first = [d for d, _, _, v in approach(atc.AtcLaneGuide(), 25., name="fork") if v][0]
  assert [len(q) for q in slowing(0.)] == [1, 0]
  for slow_from in (first - 20., first, first + 10., first + 40.):
    lane, slow = slowing(slow_from)
    assert len(lane) == 1 and len(slow) == 1
    assert lane[0] - slow[0] >= atc.SLOW_VOICE_LONG_S - DT if slow[0] < lane[0] else slow[0] - lane[0] >= atc.LANE_VOICE_LONG_S - DT
