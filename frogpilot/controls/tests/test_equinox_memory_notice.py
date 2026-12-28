"""The lane guide (equinox_atc.AtcLaneGuide) and the notice of a remembered place (laneMemoryAhead): one lane voice for each instruction."""
from types import SimpleNamespace

import pytest

from openpilot.frogpilot.controls.lib import equinox_atc as atc
from openpilot.frogpilot.controls.lib.equinox_desire import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT

DT = .05
MEMORY, TURN = atc.PROMPT_MEMORY, atc.PROMPT_TURN


def approach(guide, v=11., start=400., place=(230., 150.), name="atc", other_voice=lambda d: False, blinker=lambda d: False, beside=lambda d: False, side=BLINKER_RIGHT, prepare_until=0.):
  """Drives to the corner. Returns [(metres left, prompt, kind, voice asked)]."""
  way, out, d = "left" if side == BLINKER_LEFT else "right", [], start
  while d > 0.:
    on = blinker(d)
    ahead = side if place and place[1] < d <= place[0] else BLINKER_NONE
    prompt = guide.update(f"{name} {way}" + (" prepare" if d > prepare_until > 0. else ""), d, v, on and side == BLINKER_LEFT, on and side == BLINKER_RIGHT,
                          turn_info=0 if name == "fork" else 1 if side == BLINKER_LEFT else 2, memory_ahead=ahead,
                          car_beside=beside(d), other_voice=other_voice(d))
    out.append((d, prompt, guide.kind, bool(prompt and guide.state["voice"])))
    d -= v * DT
  return out


def spoken(run):
  """The kinds that spoke, once for each time the voice was asked for anew."""
  return [k for (_, _, k, v), before in zip(run, [(0, 0, None, False), *run], strict=False) if v and not (before[3] and before[2] == k)]


def shown(run, kind=MEMORY):
  return [d for d, p, k, _ in run if p and k == kind]


@pytest.mark.parametrize("side", [BLINKER_LEFT, BLINKER_RIGHT])
def test_it_is_up_until_the_place_is_passed_and_speaks_once(side):
  run = approach(atc.AtcLaneGuide(), side=side)
  assert 229. < max(shown(run)) <= 230. and 150. < min(shown(run)) < 151.
  assert all(p == side for _, p, k, _ in run if p and k == MEMORY)
  assert spoken(run) == [MEMORY, TURN]                      # the turn's own voice stays, 55 m before the corner


def test_only_one_of_the_two_lane_voices():
  v = 20.                                                   # 72 km/h: the lane prompt comes 120 m before a turn
  assert spoken(approach(atc.AtcLaneGuide(), v, place=None)) == [atc.PROMPT_MANUAL, TURN]
  assert spoken(approach(atc.AtcLaneGuide(), v)) == [MEMORY, TURN]                             # the place first: the lane prompt is silent and away
  run = approach(atc.AtcLaneGuide(), v, place=(112., 101.))                                    # the lane prompt first: the notice shows, silent
  assert spoken(run) == [atc.PROMPT_MANUAL, TURN] and shown(run)


def test_the_blinker_ends_it_and_it_does_not_speak_again():
  run = approach(atc.AtcLaneGuide(), blinker=lambda d: 200. < d < 215.)
  assert not [d for d in shown(run) if 200. < d < 215.] and [d for d in shown(run) if d < 200.]
  assert spoken(run) == [MEMORY, TURN]


def test_with_the_blinker_on_already_there_is_no_notice():
  assert not shown(approach(atc.AtcLaneGuide(), blinker=lambda d: d < 300.))


def test_no_voice_while_a_car_is_beside():
  run = approach(atc.AtcLaneGuide(), beside=lambda d: d > 190.)
  assert max(shown(run)) > 229. and max(d for d, _, k, v in run if v and k == MEMORY) <= 190. and spoken(run) == [MEMORY, TURN]
  assert spoken(approach(atc.AtcLaneGuide(), beside=lambda d: True)) == [TURN]


def test_an_instruction_still_being_prepared():
  """The place lies further out than the instruction acts: the notice comes, and the lane prompt afterwards does not speak again."""
  run = approach(atc.AtcLaneGuide(), 20., start=500., place=(400., 300.), prepare_until=150.)
  assert shown(run) and spoken(run) == [MEMORY, TURN]


def test_the_next_instruction_speaks_again():
  guide = atc.AtcLaneGuide()
  assert spoken(approach(guide)) == [MEMORY, TURN] and spoken(approach(guide)) == [MEMORY, TURN]


@pytest.mark.parametrize("v", [5., 11., 20.])
def test_without_a_place_nothing_is_new(v):
  assert not shown(approach(atc.AtcLaneGuide(), v, place=None)) and not shown(approach(atc.AtcLaneGuide(), v, place=None, prepare_until=150.))


def test_the_lane_prompt_of_a_fork_speaks_once_and_not_with_the_blinker_on():
  fork = {"name": "fork", "place": None, "v": 25.}
  assert spoken(approach(atc.AtcLaneGuide(), **fork)) == [atc.PROMPT_MANUAL]
  run = approach(atc.AtcLaneGuide(), blinker=lambda d: d < 200., **fork)                  # on already: the box alone
  assert shown(run, atc.PROMPT_MANUAL) and spoken(run) == []
  run = approach(atc.AtcLaneGuide(), blinker=lambda d: d < 120., **fork)                  # it answered the voice
  assert spoken(run) == [atc.PROMPT_MANUAL]
  run = approach(atc.AtcLaneGuide(), other_voice=lambda d: d > 120., **fork)              # after the other voice
  assert spoken(run) == [atc.PROMPT_MANUAL] and 118. < max(d for d, _, _, v in run if v) <= 120.
  assert spoken(approach(atc.AtcLaneGuide(), beside=lambda d: True, **fork)) == [atc.PROMPT_MANUAL]


class Messages(dict):
  recv_time = {"equinoxNavi": 0.}


def slowing(ahead_from, slow_from, until=130.):
  """Through EquinoxAtc at 11 m/s, slowing for the turn from slow_from metres. Returns when the notice and "우회전 감속" were asked for [s]."""
  line = lambda y: SimpleNamespace(y=[y] * 33)
  md = SimpleNamespace(laneLines=[line(y) for y in (-5.4, -1.8, 1.8, 5.4)], laneLineProbs=[.9] * 4, roadEdges=[line(-7.), line(7.)],
                       meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0))
  a, d, t, memory, slow, asked = atc.EquinoxAtc(), 300., 10., [], [], False
  while d > until:
    sm = Messages(equinoxNavi=SimpleNamespace(atcType="atc right", atcDesiredSpeed=30. if d <= slow_from else 0., atcTargetSpeed=20., atcTargetTurnInfo=2,
                                              atcTargetDist=d, xDistToTurn=d, xTurnInfo=2, laneMemoryAhead=2 if d <= ahead_from else 0),
                  carState=SimpleNamespace(leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False), modelV2=md,
                  frogpilotModelV2=SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False))
    sm.recv_time = {"equinoxNavi": t}
    a.update(sm, t, 11., 0., True, SimpleNamespace(equinox_atc=2, equinox_lane_change=True))
    a.finish_slowdown(True)
    speaks = bool(a.prompt) and a.lane_guide.state["voice"]
    memory += [t] if speaks and not asked else []
    slow += [t] if a.voice_info else []
    asked, t, d = speaks, t + DT, d - 11. * DT
  return memory, slow


@pytest.mark.parametrize("ahead_from, slow_from", [(250., 250.), (250., 255.), (255., 250.), (250., 262.), (262., 250.), (250., 0.)])
def test_the_notice_and_the_slowing_never_speak_over_each_other(ahead_from, slow_from):
  memory, slow = slowing(ahead_from, slow_from)
  assert len(memory) == 1 and len(slow) == (1 if slow_from else 0)
  for s in slow:
    assert memory[0] - s >= atc.SLOW_VOICE_LONG_S - DT if s < memory[0] else s - memory[0] >= atc.LANE_VOICE_LONG_S - DT
