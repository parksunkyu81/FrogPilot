"""The lane guide (equinox_atc.AtcLaneGuide): one lane voice for each instruction, and never over "○○ 감속"."""
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_atc as atc
from openpilot.frogpilot.selfdrive.controls.lib import equinox_turn_memory as tm
from openpilot.frogpilot.selfdrive.controls.lib.equinox_desire import BLINKER_LEFT, BLINKER_RIGHT

GearShifter = car.CarState.GearShifter

DT = .05
LANE, TURN = atc.PROMPT_MANUAL, atc.PROMPT_TURN


def approach(guide, v=20., start=400., name="atc", other_voice=lambda d: False, blinker=lambda d: False, side=BLINKER_RIGHT, known=None):
  """known: the corner is remembered, the turn begins so far before the navigation's point. Drives to the corner.
  Returns [(metres left, prompt, kind, voice asked)]."""
  way, out, d = "left" if side == BLINKER_LEFT else "right", [], start
  while d > 0.:
    on = blinker(d)
    prompt = guide.update(f"{name} {way}", d, v, on and side == BLINKER_LEFT, on and side == BLINKER_RIGHT,
                          turn_info=0 if name == "fork" else 1 if side == BLINKER_LEFT else 2, other_voice=other_voice(d),
                          known_m=max(0., d - known) if known is not None and d <= 100. else 0.)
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
                                              atcTargetDist=d, xDistToTurn=d, xTurnInfo=0, turnMemoryStart=0, turnMemoryDist=0.),
                  carState=SimpleNamespace(gearShifter=GearShifter.drive, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False), modelV2=md,
                  equinoxModel=SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False, equinoxTurnLatched=0))
    sm.recv_time = {"equinoxNavi": t}
    a.update(sm, t, v, 0., True, SimpleNamespace(equinox_atc=2, equinox_lane_change=True, equinox_turn_memory=0, equinox_turn_desire=True))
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


@pytest.mark.parametrize("side", [BLINKER_LEFT, BLINKER_RIGHT])
def test_a_remembered_corner_says_so_once_and_in_time(side):
  guide, v, nav = atc.AtcLaneGuide(), 10., 20.
  run = approach(guide, v, side=side, known=nav)
  assert spoken(run) == [TURN] and guide.known
  first = max(d for d, p, k, _ in run if p and k == TURN) - nav                            # before the place itself
  assert first == pytest.approx(atc.KNOWN_PROMPT_M + atc.KNOWN_PROMPT_S * v, abs=1.)
  assert (first - min(30., 12. + 2. * v)) / v > 3.5                                        # equinox_turn_memory.lead_m: the turn may start there
  assert spoken(approach(guide, v, side=side)) == [TURN] and not guide.known               # the next corner is a new one: as ever


def test_an_unknown_corner_is_as_before():
  guide = atc.AtcLaneGuide()
  run = approach(guide, 10.)
  assert not guide.known and max(d for d, p, k, _ in run if p and k == TURN) <= atc.TURN_PROMPT_M


def test_the_end_of_the_turn_forgets_the_corner():
  guide = atc.AtcLaneGuide()
  approach(guide, 10., known=20.)
  for _ in range(round((guide.REARM_S + .1) / DT)):
    guide.update("none", 0., 5., False, False)
  assert not guide.known


@pytest.mark.parametrize("mode, known", [(0, False), (1, False), (2, True)])
def test_only_the_setting_on_says_it(mode, known):
  line = lambda y: SimpleNamespace(y=[y] * 33)
  md = SimpleNamespace(laneLines=[line(y) for y in (-5.4, -1.8, 1.8, 5.4)], laneLineProbs=[.9] * 4, roadEdges=[line(-7.), line(7.)],
                       meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0))
  sm = Messages(equinoxNavi=SimpleNamespace(atcType="turn right", atcDesiredSpeed=0., atcTargetSpeed=0., atcTargetTurnInfo=2, atcTargetDist=50.,
                                            xDistToTurn=50.,
                                            xTurnInfo=2, turnMemoryStart=0, turnMemoryDist=30.),
                carState=SimpleNamespace(gearShifter=GearShifter.drive, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False), modelV2=md,
                equinoxModel=SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False, equinoxTurnLatched=0))
  sm.recv_time = {"equinoxNavi": 10.}
  a, plan = atc.EquinoxAtc(), SimpleNamespace()
  a.update(sm, 10., 8., 0., True, SimpleNamespace(equinox_atc=2, equinox_lane_change=True, equinox_turn_memory=mode, equinox_turn_desire=True))
  a.fill(plan)
  assert plan.equinoxAtcPrompt == BLINKER_RIGHT and plan.equinoxAtcPromptVoice
  assert plan.equinoxAtcPromptKind == (atc.KNOWN_CORNER_ID if known else 2)


# *** a remembered corner without a navigation turn ***

def alone(way, v=8., side=BLINKER_LEFT, memory=2, steers=True, nav=("none", 0., 0), slow_until=-1., changing_until=-1., turned_at=None, a=None, t=10.,
          gear=GearShifter.drive):
  """way: metres to the corner, frame by frame, None without it (the blinker is off, or there is none).
  Returns [(t, prompt, plan kind, voice asked)] and the guide."""
  line = lambda y: SimpleNamespace(y=[y] * 33)
  a, out = a or atc.EquinoxAtc(), []
  for left in way:
    made = turned_at is not None and left is not None and left <= turned_at
    md = SimpleNamespace(laneLines=[line(y) for y in (-5.4, -1.8, 1.8, 5.4)], laneLineProbs=[.9] * 4, roadEdges=[line(-7.), line(7.)],
                         meta=SimpleNamespace(laneChangeState=atc.LaneChangeState.laneChangeStarting if t - 10. < changing_until else 0, laneChangeDirection=0))
    code = 0 if left is None else (4 if left < 20. else 6) + side
    sm = Messages(equinoxNavi=SimpleNamespace(atcType=nav[0], atcDesiredSpeed=0., atcTargetSpeed=0., atcTargetTurnInfo=0, atcTargetDist=0., xDistToTurn=nav[1],
                                              xTurnInfo=nav[2], turnMemoryStart=code, turnMemoryDist=left or 0.),
                  carState=SimpleNamespace(gearShifter=gear, leftBlinker=side == BLINKER_LEFT, rightBlinker=side == BLINKER_RIGHT, leftBlindspot=False,
                                           rightBlindspot=False),
                  modelV2=md, equinoxModel=SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False,
                                                           equinoxTurnLatched=side if made else 0))
    sm.recv_time = {"equinoxNavi": t}
    if t - 10. < slow_until:
      a.slow_voice_t = t
    a.update(sm, t, v, 0., True, SimpleNamespace(equinox_atc=2, equinox_lane_change=True, equinox_turn_memory=memory, equinox_turn_desire=steers))
    plan = SimpleNamespace()
    a.fill(plan)
    out.append((t, plan.equinoxAtcPrompt, plan.equinoxAtcPromptKind, bool(plan.equinoxAtcPrompt and plan.equinoxAtcPromptVoice)))
    t += DT
  return out, a


def down(start, end=-8., v=8.):
  return [start - v * DT * i for i in range(round((start - end) / (v * DT)))]


def begins(run):
  return [now[0] for now, before in zip(run, [(0, 0), *run], strict=False) if now[1] and not before[1]]


@pytest.mark.parametrize("side", [BLINKER_LEFT, BLINKER_RIGHT])
def test_a_remembered_corner_without_the_navigation_says_so_once(side):
  run, _ = alone(down(90.), side=side)
  assert len(begins(run)) == 1 and all(p in (0, side) for _, p, _, _ in run)
  shown = [q for q in run if q[1]]
  assert all(k == atc.KNOWN_ALONE_ID and v for _, _, k, v in shown) and shown[-1][0] - shown[0][0] == pytest.approx(atc.AtcLaneGuide.PROMPT_S, abs=.2)
  assert 90. - 8. * (shown[0][0] - 10.) == pytest.approx(atc.KNOWN_PROMPT_M + atc.KNOWN_PROMPT_S * 8., abs=1.)
  assert run[-1][2] == atc.KNOWN_ALONE_ID                    # the box of the turn names it too


def test_the_blinker_put_on_late_says_it_at_once_and_the_turn_takes_the_box_down():
  run, _ = alone([None] * 20 + down(25.), turned_at=20.)
  assert begins(run) == [pytest.approx(11.)]
  assert sum(p > 0 for _, p, _, _ in run) * DT == pytest.approx(atc.LANE_VOICE_S, abs=.2)


def test_the_blinker_off_ends_it_and_a_blink_of_it_does_not_say_it_twice():
  way = down(50., 30.) + [None] * 20 + down(25.)
  run, _ = alone(way)
  assert len([q for q in begins(run) if q > 10.]) <= 2 and not any(p for (_, p, _, _), left in zip(run, way, strict=True) if left is None)
  run, a = alone(down(50., 15.) + [None] * 20 + down(14.))    # its four seconds were over
  assert len(begins(run)) == 1
  run, _ = alone([None] * round((a.lane_guide.REARM_S + .5) / DT), a=a, t=40.)
  assert run[-1][2] != atc.KNOWN_ALONE_ID


def test_each_corner_is_said():
  run, _ = alone(down(50.) + down(47.))
  assert len(begins(run)) == 2


@pytest.mark.parametrize("kw", [{"memory": 0}, {"memory": 1}, {"steers": False}])
def test_nothing_is_said_where_the_memory_starts_nothing(kw):
  assert not begins(alone(down(50.), **kw)[0])


def test_it_waits_for_another_voice_and_for_a_lane_change():
  for kw in ({"slow_until": 1.}, {"changing_until": 1.}):
    run, _ = alone(down(50.), **kw)
    assert len(begins(run)) == 1 and begins(run)[0] - 10. >= 1.


def test_an_instruction_far_off_does_not_take_the_corners_distance():
  run, _ = alone(down(50.), side=BLINKER_RIGHT, nav=("atc left", 400., 1))
  assert all(p in (0, BLINKER_RIGHT) and k in (0, atc.KNOWN_ALONE_ID) for _, p, k, _ in run) and len(begins(run)) == 1


def test_the_navigations_turn_is_not_said_again():
  """Its point lies before the place: the instruction is gone, the corner still ahead (00000031 357 s)."""
  a = atc.EquinoxAtc()
  first, _ = alone([None] * 110, side=BLINKER_RIGHT, nav=("atc right", 10., 2), a=a)
  assert len(begins(first)) == 1 and first[0][2] == 2
  run, _ = alone(down(22., 0.), side=BLINKER_RIGHT, a=a, t=first[-1][0] + DT)
  assert not begins(run)
  run, _ = alone([None] * round((a.lane_guide.REARM_S + .5) / DT) + down(40.), side=BLINKER_RIGHT, a=a, t=run[-1][0] + DT)
  assert len(begins(run)) == 1


@pytest.mark.parametrize("gear", [GearShifter.park, GearShifter.reverse, GearShifter.neutral])
@pytest.mark.parametrize("way, nav, kind", [([None], ("turn left", 20., 1), 2), ([12.], ("none", 0., 0), atc.KNOWN_ALONE_ID)])
def test_a_parked_car_keeps_the_prompt_for_the_drive(gear, way, nav, kind):
  """Nothing is shown or heard in P: the turn just after the start was told to nobody (00000071 83 s, its turn at 113 s)."""
  a = atc.EquinoxAtc()
  parked, _ = alone(way * 200, v=0., nav=nav, a=a, gear=gear)
  assert not begins(parked) and not any(voice for *_, voice in parked)
  run, _ = alone(way * 200, v=0., nav=nav, a=a, t=parked[-1][0] + DT)
  assert begins(run) == [run[0][0]] and run[0][2] == kind and run[0][3]


def test_a_prompt_told_before_parking_is_not_told_again():
  a, nav = atc.EquinoxAtc(), ("turn left", 20., 1)
  first, _ = alone([None] * 20, v=0., nav=nav, a=a)
  parked, _ = alone([None] * 200, v=0., nav=nav, a=a, t=first[-1][0] + DT, gear=GearShifter.park)
  run, _ = alone([None] * 200, v=0., nav=nav, a=a, t=parked[-1][0] + DT)
  assert first[0][3] and not begins(run)
  gone, _ = alone([None] * round((a.lane_guide.REARM_S + .5) / DT), v=0., a=a, t=run[-1][0] + DT, gear=GearShifter.park)
  run, _ = alone([None] * 20, v=0., nav=nav, a=a, t=gone[-1][0] + DT)
  assert len(begins(run)) == 1


def test_the_memorys_numbers():
  assert {tm.ALONE["left"]: 1, tm.ALONE["right"]: 2, tm.AHEAD["left"]: 1, tm.AHEAD["right"]: 2} == atc.MEMORY_ALONE


TestEquinoxLaneVoice = pytest.collect(globals())
