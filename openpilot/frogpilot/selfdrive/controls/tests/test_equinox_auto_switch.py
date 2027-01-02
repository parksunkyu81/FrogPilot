import json
import os

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_switch as sw
from openpilot.frogpilot.selfdrive.controls.lib.equinox_auto_switch import AUTO, LOG, OFF, ON

BOTH = {"places": AUTO, "turns": AUTO, "cameras": AUTO}
CAN = {"places": True, "turns": True, "cameras": True}


def cues(good, bad, others_braked, others, gen=1):
  line = {"mode": LOG, "gen": gen, "after": 5.}
  return ([{**line, "end": "brake"}] * good + [{**line, "end": "none"}] * bad +
          [{**line, "end": "brake", "other": True}] * others_braked + [{**line, "end": "gas", "other": True}] * (others - others_braked))


def held(undone, kept, gen):
  line = {"mode": ON, "gen": gen, "after": 3., "held": True}
  return [{**line, "end": "none", "undo": False}] * kept + [{**line, "end": "gas", "undo": True}] * undone


def turns(both, fixed, neither, gen=1, **kw):
  line = {"event": "turn", "turns": 3, "blink": True, "mode": LOG, "gen": gen, **kw}
  return [{**line, "sig": 20., "would": 20.}] * both + [{**line, "sig": 4., "would": 20.}] * fixed + [{**line, "sig": None, "would": None}] * neither


def started(undone, kept, gen, sig=20.):
  line = {"mode": ON, "gen": gen, "turns": 3, "blink": True, "sig": sig}
  return [{**line, "event": "turn", "used": True}] * kept + [{"event": "forgot", "mode": ON, "gen": gen, "why": "pushed back"}] * undone


def cameras(good, turned_off, missing=0, other=0, gen=1, mode=LOG):
  """missing: passed, and the phone showed none; other: the phone showed another limit"""
  line = {"event": "camera", "limit": 50, "phone": 50, "passed": True, "mode": mode, "gen": gen}
  return ([{**line, "phone": None}] * missing + [{**line, "phone": 60}] * other + [{**line, "phone": None, "passed": False}] * turned_off + [line] * good)


def write(folder, feature, events, how="a"):
  os.makedirs(folder, exist_ok=True)
  with open(os.path.join(folder, sw.LOGS[feature]), how) as f:
    f.write("".join(json.dumps(e) + "\n" for e in events))


def new(tmp_path):
  folder = str(tmp_path / "equinox")
  return folder, sw.Switch(folder)


# *** switching on ***

def test_places_are_switched_on_once_enough_cues_were_right(tmp_path):
  folder, s = new(tmp_path)
  assert s.look(BOTH, CAN)["places"]["on"] is False
  write(folder, "places", cues(32, 27, 12, 40))
  state = s.look(BOTH, CAN)
  assert state["places"]["on"] is False and state["places"]["tell"] is None and sw.effective("places", AUTO, folder) == LOG      # one cue short
  write(folder, "places", cues(1, 0, 0, 0))
  state = s.look(BOTH, CAN)
  assert state["places"]["on"] is True and state["places"]["tell"] == "on" and state["places"]["gen"] == 2
  assert sw.effective("places", AUTO, folder) == ON and sw.effective("turns", AUTO, folder) == LOG
  assert ["감속하는 곳 기억", "자동으로 켬 (맞음 33, 헛동작 27)", "on"] in state["lines"]


@pytest.mark.parametrize("events", [
  cues(26, 34, 0, 40),              # under 45 %
  cues(33, 27, 15, 40),             # not so much better than where it expects no brake
  cues(60, 0, 0, 39),               # nothing to compare it with
  cues(33, 27, 8, 40, gen=0),       # from before the last change
  [{**e, "mode": ON} for e in cues(33, 27, 8, 40)],
  [{**e, "after": 8.1} for e in cues(33, 27, 0, 40)],
])
def test_places_stay_off(tmp_path, events):
  folder, s = new(tmp_path)
  write(folder, "places", events)
  assert s.look(BOTH, CAN)["places"]["on"] is False


def test_places_wait_while_engine_braking_is_off(tmp_path):
  folder, s = new(tmp_path)
  write(folder, "places", cues(40, 20, 8, 40))
  state = s.look(BOTH, {**CAN, "places": False})
  assert state["places"]["on"] is False and "엔진브레이크 꺼짐" in state["lines"][0][1]
  assert s.look(BOTH, CAN)["places"]["on"] is True


@pytest.mark.parametrize("events,on", [
  (turns(8, 3, 4), True),
  (turns(8, 3, 3), False),                      # 14 turns
  (turns(9, 2, 4), False),                      # helps too little
  (turns(7, 3, 5), False),                      # right too seldom
  (turns(8, 3, 4, blink=False), False),         # the driver's own
  (turns(8, 3, 4, turns=0), False),             # corners it does not know
  (turns(8, 3, 4, gen=2), False),
])
def test_turns_are_switched_on_when_the_signal_comes_right_more_often(tmp_path, events, on):
  folder, s = new(tmp_path)
  write(folder, "turns", events)
  assert s.look(BOTH, CAN)["turns"]["on"] is on


def test_a_signal_too_early_is_not_right():
  assert [sw.right(m) for m in (None, 9.9, 10., 40., 40.1)] == [False, False, True, True, False]


@pytest.mark.parametrize("events,on", [
  (cameras(9, 3), True),
  (cameras(9, 2), False),                       # 11 cameras
  (cameras(8, 4), False),
  (cameras(10, 1, missing=1), True),
  (cameras(10, 0, missing=1, other=1), False),  # right often enough, but twice plainly wrong
  (cameras(12, 0, gen=2), False),
  (cameras(12, 0, mode=ON), False),
  ([{"event": "used", "mode": LOG, "gen": 1}] * 12, False),
])
def test_cameras_are_switched_on_when_the_phone_shows_the_same(tmp_path, events, on):
  folder, s = new(tmp_path)
  write(folder, "cameras", events)
  state = s.look(BOTH, {**CAN, "cameras": False})
  assert state["cameras"]["on"] is False and "카메라 감속 꺼짐" in state["lines"][2][1]
  assert s.look(BOTH, CAN)["cameras"]["on"] is on


@pytest.mark.parametrize("events,on", [
  (cameras(6, 6, gen=2, mode=ON), True),        # the fewest in a row in the replay were 7
  (cameras(5, 7, gen=2, mode=ON), False),
  (cameras(9, 0, missing=2, gen=2, mode=ON), True),
  (cameras(0, 0, missing=2, other=1, gen=2, mode=ON), False),
  (cameras(0, 12, gen=2), True),                # not from when it was on
])
def test_cameras_end_when_the_phone_shows_others(tmp_path, events, on):
  folder, s = new(tmp_path)
  write(folder, "cameras", cameras(12, 0))
  state = s.look(BOTH, CAN)
  assert state["cameras"]["on"] is True and ["카메라 위치 기억", "자동으로 켬 (맞음 12, 헛동작 0)", "on"] in state["lines"]
  assert sw.notice(sw.to_tell(folder))[0] == "내비가 멈춰도 카메라에서 줄입니다"
  write(folder, "cameras", events)
  state = s.look(BOTH, CAN)
  assert state["cameras"]["on"] is on and ("헛동작" in state["lines"][2][1])


# *** and back ***

def switched_on(tmp_path, feature):
  folder, s = new(tmp_path)
  write(folder, feature, cues(40, 20, 8, 40) if feature == "places" else turns(8, 5, 2))
  assert s.look(BOTH, CAN)[feature]["on"] is True
  return folder, s


@pytest.mark.parametrize("feature,few,many", [
  ("places", held(4, 30, 2), held(1, 0, 2)),
  ("turns", started(2, 8, 2), started(1, 0, 2)),
])
def test_too_many_undone_end_it(tmp_path, feature, few, many):
  folder, s = switched_on(tmp_path, feature)
  write(folder, feature, list(reversed(few)) if feature == "places" else few)
  assert s.look(BOTH, CAN)[feature]["on"] is True
  write(folder, feature, [e for e in few if e.get("undo") or e.get("event") == "forgot"] + many if feature == "places" else many)
  state = s.look(BOTH, CAN)
  assert state[feature]["on"] is False and state[feature]["tell"] == "off" and state[feature]["ended"] == 1
  assert sw.effective(feature, AUTO, folder) == LOG and state["lines"][sw.FEATURES.index(feature)][2] == "ended"


def test_the_drivers_foot_ends_it_before_a_full_count(tmp_path):
  folder, s = switched_on(tmp_path, "places")
  write(folder, "places", held(5, 0, 2))
  assert s.look(BOTH, CAN)["places"]["on"] is False


def test_turns_end_when_the_signal_comes_wrong(tmp_path):
  folder, s = switched_on(tmp_path, "turns")
  write(folder, "turns", started(0, 7, 2) + started(0, 7, 2, sig=3.))
  assert s.look(BOTH, CAN)["turns"]["on"] is True
  write(folder, "turns", started(0, 1, 2, sig=None))
  assert s.look(BOTH, CAN)["turns"]["on"] is False


def test_after_an_end_twice_as_much_is_needed_and_after_two_nothing_helps(tmp_path):
  folder, s = switched_on(tmp_path, "places")
  write(folder, "places", held(5, 0, 2))
  assert s.look(BOTH, CAN)["places"]["gen"] == 3
  write(folder, "places", cues(40, 20, 8, 40, gen=3))
  assert s.look(BOTH, CAN)["places"]["on"] is False
  write(folder, "places", cues(40, 20, 8, 40, gen=3))
  assert s.look(BOTH, CAN)["places"]["on"] is True
  write(folder, "places", held(5, 0, 4))
  assert s.look(BOTH, CAN)["places"]["ended"] == 2
  write(folder, "places", cues(100, 0, 0, 100, gen=5) * 2)
  state = s.look(BOTH, CAN)
  assert state["places"]["on"] is False and state["lines"][0][1] == "맞지 않아 기록만"
  s.look({**BOTH, "places": LOG}, CAN)                    # until the driver touches the setting
  assert s.look(BOTH, CAN)["places"]["ended"] == 0


# *** the driver's own choice ***

@pytest.mark.parametrize("setting", [OFF, LOG, ON])
def test_nothing_changes_a_choice_of_the_driver(tmp_path, setting):
  folder, s = new(tmp_path)
  chosen = {"places": setting, "turns": setting, "cameras": setting}
  s.look(chosen, CAN)
  gen = sw.generation("places", folder)
  write(folder, "places", cues(60, 0, 0, 40, gen) + held(15, 0, gen))
  write(folder, "turns", turns(0, 15, 0, gen) + started(10, 0, gen))
  write(folder, "cameras", cameras(12, 0, gen=gen) + cameras(0, 12, gen=gen, mode=ON))
  state = s.look(chosen, CAN)
  for feature in sw.FEATURES:
    assert sw.effective(feature, setting, folder) == setting
    assert state[feature]["on"] is (setting == ON) and state[feature]["tell"] is None and state[feature]["gen"] == gen
  assert len(state["lines"]) == (0 if setting == OFF else 3)


def test_auto_goes_on_from_on(tmp_path):
  folder, s = new(tmp_path)
  s.look({**BOTH, "turns": ON}, CAN)
  assert s.look(BOTH, CAN)["turns"]["on"] is True
  write(folder, "turns", started(3, 0, sw.generation("turns", folder)))
  assert s.look(BOTH, CAN)["turns"]["on"] is False


# *** the file, the notice, the thread ***

def test_a_broken_file_or_line_is_log_only(tmp_path):
  folder, s = new(tmp_path)
  assert sw.effective("places", AUTO, folder) == LOG and sw.generation("places", folder) == 0 and sw.to_tell(folder) == 0
  os.makedirs(folder)
  for text in ("", "{", "[]", '{"places": 3}', '{"places": {"on": "yes", "gen": null}}'):
    with open(os.path.join(folder, sw.STATE), "w") as f:
      f.write(text)
    assert sw.effective("places", AUTO, folder) == LOG and sw.generation("places", folder) == 0 and sw.to_tell(folder) == 0
  with open(os.path.join(folder, sw.LOGS["places"]), "w") as f:
    f.write('{"mode":1,"gen"\n\n7\n{"when":1}\n')
  assert s.look(BOTH, CAN)["places"]["on"] is False


def test_the_older_log_counts_too(tmp_path):
  folder, s = new(tmp_path)
  write(folder, "places", cues(40, 20, 8, 40))
  os.replace(os.path.join(folder, sw.LOGS["places"]), os.path.join(folder, sw.LOGS["places"] + ".1"))
  assert s.look(BOTH, CAN)["places"]["on"] is True


def test_the_notice(tmp_path):
  folder, s = switched_on(tmp_path, "places")
  assert sw.notice(sw.to_tell(folder)) == ("이제 미리 속도를 줄입니다", "자주 브레이크 밟으신 곳에서")
  write(folder, "turns", turns(8, 5, 2))
  s.look(BOTH, CAN)
  assert sw.notice(sw.to_tell(folder)) == ("이제 미리 속도를 줄입니다", "이제 회전을 제때 시작합니다")
  s.told()
  assert sw.to_tell(folder) == 0 and sw.effective("places", AUTO, folder) == ON
  assert sw.notice(2) == ("미리 줄이기를 그만합니다", "가스를 자주 밟으셔서 껐습니다") and sw.notice(0) == ("", "")
  assert sw.notice(8) == ("회전 시작을 원래대로 합니다", "기억한 위치가 잘 맞지 않아 껐습니다")
  assert set(sw.NOTICES) == set(sw.TELL.values()) and sum(sw.TELL.values()) < 256      # frogpilotPlan.equinoxAutoSwitched is a UInt8


def test_it_looks_only_with_the_ignition_off(tmp_path):
  folder, s = new(tmp_path)
  write(folder, "places", cues(40, 20, 8, 40))
  w = sw.Watch(s)
  for t in range(100):
    w.update(1000. + t, 1000., BOTH, CAN)
  assert not os.path.exists(os.path.join(folder, sw.STATE))
  w.update(1100., None, BOTH, CAN)
  assert not os.path.exists(os.path.join(folder, sw.STATE))          # the last lines may still come
  w.update(1100. + sw.SETTLE_S, None, BOTH, CAN)
  assert sw.effective("places", AUTO, folder) == ON and sw.to_tell(folder) == 1
  # the next drive: told a moment in, and nothing else
  for t in range(30):
    w.update(2000. + t, 2000., BOTH, CAN)
    assert (sw.to_tell(folder) == 0) is (t >= sw.TOLD_S)
  assert sw.effective("places", AUTO, folder) == ON


def test_a_setting_changed_with_the_ignition_off_is_seen(tmp_path):
  folder, s = new(tmp_path)
  w = sw.Watch(s)
  for t, setting in ((0., LOG), (5., LOG), (6., ON), (7., AUTO)):
    w.update(t, None, {**BOTH, "turns": setting}, CAN)
  assert sw.effective("turns", AUTO, folder) == ON


TestEquinoxAutoSwitch = pytest.collect(globals())
