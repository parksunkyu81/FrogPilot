import json
import math
import os
import tempfile
from types import SimpleNamespace

import pytest

from cereal import log
from openpilot.frogpilot.controls.lib import equinox_desire as ed
from openpilot.frogpilot.controls.lib import equinox_lane_memory as lm
from openpilot.frogpilot.controls.lib.equinox_lane_memory import ALREADY, LATE, LEFT, MOVED, RIGHT, STAYED, Approvals, LaneMemory, Memory, Visit, record

LaneChangeState = log.LaneChangeState
DT, V = .05, 10.                 # 10 m/s
LA, LO = 37., 127.
CORNER_M = 400.                  # from the start of the drive to the corner


class Line:
  def __init__(self, y):
    self.y = [y] * 33


def drive(lane, side=RIGHT, change_at=None, blinker_at=180., lane_open=lambda left_m: True, dist_error=0., aside=0., gps=True, by_hand=False, turn=True,
          bsm=False, speed=V, start=0., cancel=False, crosses=True, obeys=True, push_back=None, other_way=0.):
  """One drive north to a corner. *_at: metres before it. The car changes lanes at change_at, or when the memory says so (obeys).
  push_back: the driver pushes the other way this long after such a start [s]. other_way: the road drifts this far aside [m] over the last 130 m."""
  sign = 1. if side == RIGHT else -1.
  t, d, x, yaw, began, pushed = start, 0., 0., 0., change_at, None
  while d < CORNER_M + 60.:
    left_m = CORNER_M - d
    if began is None and obeys and lane.go:
      began, pushed = left_m, t
    # a lane is 3 m: 30 m of road, a gentle S of the wheels
    changing = began is not None and began - 30. < left_m <= began
    curvature = other_way / 900. if other_way and 100. < left_m <= 130. else 0.
    if changing:
      curvature = sign * (12. / 900. if left_m > began - 15. else -12. / 900.)
    if turn and left_m <= 0. and abs(yaw) < math.pi / 2:
      curvature = sign / 10.
    yaw += curvature * speed * DT
    d += speed * DT
    x += math.sin(yaw) * speed * DT if not other_way else 0.
    t += DT
    over = began is not None and left_m <= began - 15. and crosses
    edge = 5. if lane_open(left_m) and not over else 1.
    mid = 0.
    if changing and crosses:        # the lines go by: the car nears the line, then the next lane's lines are its own
      mid = sign * (-1.5 if left_m > began - 15. else 1.5) * (1. - abs(left_m - began + 15.) / 15.)
    lines = [Line(-1.8 + mid - edge), Line(-1.8 + mid), Line(1.8 + mid), Line(1.8 + mid + edge)]
    on = 0. < left_m <= blinker_at
    back = push_back is not None and pushed is not None and 0. <= t - pushed - push_back < .3
    fix = lm.Gps(t=t, la=LA + d / lm.M_PER_DEG, lo=LO + (x + aside) / (lm.M_PER_DEG * math.cos(math.radians(LA))), error=2., ok=True, speed=speed,
                 bearing=math.degrees(yaw) % 360.) if gps else None
    lane.update(SimpleNamespace(
      t=t, when=int(t), v=speed, curvature=curvature, left=on and side == LEFT, right=on and side == RIGHT, left_bsm=bsm, right_bsm=bsm,
      pressed=back, torque=2. * sign if back else 0., lat_active=True, lane_change=(2 if left_m > began - 25. else 3) if changing and not by_hand else 0,
      lines=lines, probs=[0., .9, .9, 0.], edges=[Line(-1.8 + mid - edge), Line(1.8 + mid + edge)],
      atc_type=f"atc {side}" + (" canceled" if cancel else "") if left_m > 0. else "none", info=(1 if side == LEFT else 2) if left_m > 0. else 0,
      dist=max(left_m + dist_error, 0.), gps=fix))
  return t


def new_lane(path=None, mode=lm.LOG):
  events = []
  q = LaneMemory(path, log=lambda line: events.append(json.loads(line)), mode=mode)
  q.events = events
  return q


def again(lane, **kw):
  """The next drive: the clock goes on, what the module kept of the road does not."""
  lane.events.clear()
  drive(lane, start=lane.t + 100., **kw)


def results(lane):
  return [w["is"] for e in lane.events if e["event"] == "turn" for w in e["starts"]]


def names(lane):
  return [e["event"] for e in lane.events]


def learned(n=3, side=RIGHT, mode=lm.LOG, approve=False, **kw):
  """A lane memory after n drives in which the driver changed lanes 150 m before the corner."""
  lane = new_lane(mode=mode)
  drive(lane, side=side, **{"change_at": 150., **kw})
  for _ in range(n - 1):
    again(lane, side=side, **{"change_at": 150., **kw})
  if approve:
    assert lane.approvals.approve(place(lane))
  lane.events.clear()
  return lane


def place(lane):
  return max((p for q in lane.memory.places for p in q), key=lambda p: p.counts[MOVED])


OPENS = {"lane_open": lambda left_m: left_m < 155.}         # a turn lane that opens 155 m before the corner


# *** which place is ready ***

@pytest.mark.parametrize("side", [LEFT, RIGHT])
def test_a_place_is_ready_after_three_changes(side):
  lane = learned(2, side)
  assert not place(lane).ready
  again(lane, side=side)
  assert results(lane) == [] and lane.go == 0
  lane = learned(3, side)
  assert place(lane).ready and place(lane).counts[MOVED] == 3
  again(lane, side=side, change_at=150.)
  assert results(lane) == ["right"]


def test_a_change_by_hand_counts_the_same():
  lane = learned(3, by_hand=True)
  assert [c["by"] for v in lane.memory.visits for c in v.changes] == ["hand"] * 3 and place(lane).ready


def test_a_lane_change_that_crossed_no_line_is_none():
  lane = learned(3, crosses=False)
  assert [c["real"] for v in lane.memory.visits for c in v.changes] == [False] * 3
  assert lane.memory.places == [[]]


def test_what_each_approach_says():
  lane = learned(3)
  again(lane)                                        # the blinker, the lane there, no change
  again(lane, lane_open=lambda left_m: False)        # in the last lane already
  again(lane, blinker_at=100.)                       # the blinker only after the place
  p = place(lane)
  assert p.labels == [MOVED] * 3 + [STAYED, ALREADY, LATE]
  assert p.ready                                     # 3 of 4
  again(lane)
  assert not place(lane).ready                       # 3 of 5


def test_a_change_the_road_does_not_need_makes_no_place():
  """The left turn by the home: those in the last lane already take the very same way."""
  lane = learned(3, side=LEFT)
  for _ in range(4):
    again(lane, side=LEFT, lane_open=lambda left_m: False)
  same = [p for q in lane.memory.places for p in q][0]
  other = learned(3, side=LEFT)
  for _ in range(4):
    again(other, side=LEFT, lane_open=lambda left_m: False, other_way=12.)
  assert same.needless is False                      # a lane further is another way
  assert Visit.load(lane.memory.visits[0].dump()).changes == lane.memory.visits[0].changes
  # the same way with the change and without: only the lines went by
  flat = [Visit.load(v.dump()) for v in lane.memory.visits]
  for v in flat:
    v.th[:] = 0.
  m = Memory(None)
  m.set(flat)
  assert m.places[0][0].needless and not m.places[0][0].ready


def test_two_places_before_one_turn():
  lane = learned(3)
  for _ in range(3):
    again(lane, change_at=260., blinker_at=300.)
  assert sorted(p.where["s"].mean() for q in lane.memory.places for p in q) == pytest.approx([-265., -155.], abs=5.)


def test_a_place_not_used_for_90_days_rests():
  lane = learned(3)
  assert lane.memory.near[RIGHT].places
  other = Visit.load(lane.memory.visits[0].dump())
  other.when += lm.NOT_SEEN_FOR_S + 1000
  other.changes = []
  lane.memory.add(other)
  assert not lane.memory.near[RIGHT].places


# *** when it starts ***

def test_it_starts_only_when_on_and_approved():
  for mode, approve, sent in ((lm.LOG, True, False), (lm.ON, False, False), (lm.ON, True, True)):
    lane = learned(3, mode=mode, approve=approve)
    again(lane, change_at=None if sent else 150.)
    start = next(e for e in lane.events if e["event"] == "start")
    assert (start["sent"], start["approved"]) == (sent, approve)
    assert results(lane) == ["right"]
    if sent:
      assert 125. <= next(e for e in lane.events if e["event"] == "turn")["changed"][0][0] <= 180.
      assert lane.approvals.list[0]["done"] == 1 and lane.approvals.list[0]["on"]


@pytest.mark.parametrize("kw", [{"bsm": True}, {"speed": 3.}, {"dist_error": -120.}, {"gps": False}, {"cancel": True}, {"blinker_at": 0.}, {"aside": 40.},
                                {"lane_open": lambda left_m: False}, {"side": LEFT}])
def test_nothing_without_every_condition(kw):
  lane = learned(3, mode=lm.ON, approve=True)
  again(lane, **kw)
  assert "start" not in names(lane)


def test_the_lane_seen_a_moment_ago_is_enough_but_not_one_across_the_line():
  lane = learned(3, mode=lm.ON, approve=True)
  again(lane, lane_open=lambda left_m: left_m > 200.)
  assert "start" in names(lane)
  lane = learned(3, mode=lm.ON, approve=True)
  again(lane, change_at=205., blinker_at=230.)       # the driver was earlier and is in that lane
  assert "start" not in names(lane)


def test_the_start_is_short_and_comes_once():
  lane, up = learned(3, mode=lm.ON, approve=True), []
  whole = lane.update
  lane.update = lambda s: (whole(s), up.append(lane.go))[0]
  again(lane, obeys=False)
  assert 1.4 <= sum(g == lm.GO[RIGHT] for g in up) * DT <= 1.6 and set(up) == {0, 2}
  assert names(lane).count("start") == 1 and "not_started" in names(lane)


# *** what switches a place off ***

@pytest.mark.parametrize("side", [LEFT, RIGHT])
def test_a_push_the_other_way_switches_the_place_off(side):
  lane = learned(3, side, mode=lm.ON, approve=True)
  again(lane, side=side, push_back=.5)
  assert [e["why"] for e in lane.events if e["event"] == "off"] == ["pushed back"]
  again(lane, side=side)
  assert not any(e.get("sent") for e in lane.events)
  assert not lane.approvals.approve(place(lane))     # only after two more changes of the driver's own
  again(lane, side=side, change_at=150.)
  assert not lane.approvals.list[0]["on"]
  again(lane, side=side, change_at=150.)              # and then by itself
  assert lane.approvals.list[0]["on"] and names(lane)[-1] == "approved"


def test_straightening_the_car_after_the_change_does_not():
  lane = learned(3, mode=lm.ON, approve=True)
  again(lane, push_back=2.6)
  assert "off" not in names(lane) and lane.approvals.list[0]["on"]


def test_a_start_that_crossed_no_line_switches_the_place_off():
  lane = learned(3, mode=lm.ON, approve=True)
  again(lane, crosses=False)
  assert [e["why"] for e in lane.events if e["event"] == "off"] == ["no line crossed"] and not lane.approvals.list[0]["on"]


# *** a place switches itself on ***

def more(lane, **kw):
  """The next drive, with what was written in the drives before."""
  before = list(lane.events)
  again(lane, **kw)
  lane.events[:0] = before


def row(lane):
  return [r["row"] for e in lane.events if e["event"] == "turn" for r in e["starts"] if "row" in r]


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("mode", [lm.LOG, lm.ON])
def test_two_right_starts_in_a_row_switch_a_place_on(mode, side):
  lane = learned(3, side, mode=mode)
  more(lane, side=side, change_at=150.)
  assert row(lane) == [1] and "approved" not in names(lane) and not lane.approvals.list[0]["on"]
  more(lane, side=side, change_at=150.)
  assert row(lane) == [1, 2] and names(lane).count("approved") == 1 and lane.approvals.list[0]["on"]
  assert not any(e.get("sent") for e in lane.events)           # nothing went out while it was being learned
  lane.events.clear()
  more(lane, side=side, change_at=None if mode == lm.ON else 150.)
  assert next(e["sent"] for e in lane.events if e["event"] == "start") == (mode == lm.ON) and results(lane) == ["right"] and "approved" not in names(lane)


@pytest.mark.parametrize("kw, was", [({"change_at": None}, "wrong"), ({"change_at": 95.}, "early"), ({"change_at": 150., "crosses": False}, "wrong")])
def test_a_start_that_was_not_right_begins_the_count_more(kw, was):
  lane = learned(3, mode=lm.ON)
  more(lane, change_at=150.)
  more(lane, **{"obeys": False, **kw})
  assert results(lane) == ["right", was] and row(lane) == [1, 0] and "approved" not in names(lane)
  more(lane, change_at=150.)
  assert row(lane) == [1, 0, 1] and not lane.approvals.list[0]["on"]
  more(lane, change_at=150.)
  assert row(lane)[-1] == 2 and lane.approvals.list[0]["on"]


def test_a_drive_past_the_turn_without_a_change_counts_against_the_place():
  lane = learned(3)
  more(lane, change_at=150.)
  onward = {"start": 0., "turn": False, "blinker_at": 0.}
  more(lane, turn=False, obeys=False)
  drive(lane, **{**onward, "start": lane.t + DT})              # the road goes on
  assert "no_turn" in names(lane) and lane.approvals.list[0]["right"] == 0
  lane = learned(3)
  more(lane, change_at=150.)
  more(lane, turn=False, change_at=150.)                      # the lane was right, the turn was not made: neither for nor against
  drive(lane, **{**onward, "start": lane.t + DT})
  assert "no_turn" in names(lane) and lane.approvals.list[0]["right"] == 1


def test_a_place_that_is_on_loses_it_while_only_logging():
  lane = learned(5)
  assert lane.approvals.list[0]["on"]
  more(lane, obeys=False)
  assert not lane.approvals.list[0]["on"] and lane.approvals.list[0]["right"] == 0


def test_the_drivers_own_push_says_nothing_against_a_place_that_is_on():
  lane = learned(3, mode=lm.ON, approve=True)
  more(lane, change_at=185., blinker_at=190.)                 # already moving over when the place would have started
  start = next(e for e in lane.events if e["event"] == "start")
  assert not start["sent"] and start["changing"] in (2, 3) and row(lane) == [] and lane.approvals.list[0]["on"]


def test_a_place_the_owner_switched_off_stays_off():
  lane = learned(5, mode=lm.ON)
  assert lane.approvals.list[0]["on"]
  lane.approvals.owner_off(place(lane))
  for _ in range(4):
    more(lane, change_at=150.)
  assert not lane.approvals.list[0]["on"] and "approved" not in names(lane) and not any(e.get("sent") for e in lane.events)
  assert lane.approvals.approve(place(lane)) and lane.approvals.list[0]["on"]       # the owner again, at once


def test_an_approach_without_the_blinker_or_already_in_the_lane_does_not_count():
  lane = learned(3)
  more(lane, change_at=150.)
  more(lane, blinker_at=0.)
  more(lane, lane_open=lambda left_m: False)
  assert row(lane) == [1] and lane.approvals.list[0]["right"] == 1
  more(lane, change_at=150.)
  assert lane.approvals.list[0]["on"]


def test_the_count_survives_a_restart_and_an_older_file():
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "places.json")
    lane = learned(3)
    lane.approvals.path = path
    more(lane, change_at=150.)
    other = learned(4)                                          # the same road after a restart
    other.approvals = Approvals(path)
    other.approvals.load()
    assert other.approvals.list[0]["right"] == 1 and not other.approvals.list[0]["on"]
    more(other, change_at=150.)
    assert other.approvals.list[0]["on"]
    del other.approvals.list[0]["right"]                        # written by the version before
    other.approvals.save()
    other.approvals.load()
    more(other, change_at=150.)
    assert other.approvals.list[0]["on"] and other.approvals.list[0]["right"] == 1


# *** the lane change logic takes it as a push, and only that ***

def desire(memory_go=0, dist=300., blinker=RIGHT, atc="atc right", torque=0., v=12., bsm=False, room=True, nudgeless=False, seconds=4., speed_first=1.):
  """True: a lane change toward the blinker started."""
  toggles = SimpleNamespace(lane_changes=True, nudgeless=nudgeless, equinox_lane_change_low_speed=40, equinox_turn_desire=True)
  line = lambda y: SimpleNamespace(x=[float(i * 5) for i in range(33)], y=[y] * 33)
  outer, edge = (.9, 9.) if room else (.05, 2.6)
  md = SimpleNamespace(laneLines=[line(-5.2), line(-1.7), line(1.7), line(5.2)], laneLineProbs=[outer, .9, .9, outer], roadEdges=[line(-edge), line(edge)],
                       position=line(0.), meta=SimpleNamespace(desireState=[1.] + [0.] * 7))
  dh = ed.EquinoxDesireHelper()
  for i in range(round((speed_first + seconds) / DT)):
    on = i * DT >= speed_first
    CS = SimpleNamespace(vEgo=v, aEgo=0., leftBlinker=on and blinker == LEFT, rightBlinker=on and blinker == RIGHT, steeringPressed=abs(torque) >= 1.,
                         steeringTorque=torque, steeringAngleDeg=0., leftBlindspot=bsm, rightBlindspot=bsm)
    dh.update_frogpilot(CS, True, 1., md, toggles, atc, dist, lat_engaged=True, memory_go=memory_go if on else 0)
    if dh.lane_change_state == LaneChangeState.laneChangeStarting:
      return True
  return False


@pytest.mark.parametrize("side", [LEFT, RIGHT])
def test_the_memory_stands_in_for_the_push(side):
  kw = {"blinker": side, "atc": f"atc {side}"}
  assert not desire(**kw)
  assert desire(torque=-2. if side == RIGHT else 2., **kw)
  assert desire(memory_go=lm.GO[side], **kw)


@pytest.mark.parametrize("kw", [{"dist": 90.}, {"atc": "atc right canceled"}, {"atc": "atc left"}, {"blinker": LEFT}, {"blinker": None}, {"torque": 2.},
                                {"bsm": True}, {"v": 3.}])
def test_the_memory_gets_through_no_other_rule(kw):
  assert desire(memory_go=lm.GO[RIGHT])
  assert not desire(memory_go=lm.GO[RIGHT], **kw)


@pytest.mark.parametrize("kw", [{"atc": ""}, {"atc": "fork right", "dist": 50.}, {"dist": 600., "room": False}])
def test_the_memory_does_nothing_outside_the_turns_push_zone(kw):
  assert desire(memory_go=lm.GO[RIGHT], **kw) == desire(**kw)


# *** files and the thread ***

def test_file_survives_a_cut_line_and_stays_small(monkeypatch):
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "new", "visits.jsonl")      # the folder is made
    drive(new_lane(path), change_at=150.)

    def read():
      with open(path) as f:
        return f.read()

    def write(text):
      with open(path, "w") as f:
        f.write(text)

    def load():
      m = Memory(path)
      m.load()
      return m.visits
    line = read()
    write(line + line[:200] + "\n" + '{"v":1}\n' + "[]\n")
    assert len(load()) == 1 and load()[0].dump() + "\n" == line
    monkeypatch.setattr(lm, "VISITS_MAX", 8)
    write(line * 30)
    assert len(load()) == 8 and len(read().splitlines()) == 8


def test_a_line_after_a_power_cut_is_not_lost():
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "visits.jsonl")
    drive(new_lane(path), change_at=150.)
    with open(path, "ab") as f:
      f.write(b'{"v":2,"side":"ri\xff\x00')
    lane = new_lane(path)
    lane.memory.load()
    drive(lane, change_at=150.)
    m = Memory(path)
    m.load()
    assert len(m.visits) == 2


def test_approvals_file():
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "places.json")
    lane = learned(3)
    a = Approvals(path)
    a.load()
    assert a.list == [] and a.approve(place(lane))
    b = Approvals(path)
    b.load()
    assert b.find(place(lane))["on"]
    for text in ("", "{", "[1]", '[{"side":"right"}]', '{"side":"right"}'):      # not readable: nothing is approved
      with open(path, "w") as f:
        f.write(text)
      b.load()
      assert b.list == []


def test_no_file_is_an_empty_memory():
  m = Memory(os.path.join(tempfile.gettempdir(), "no such folder", "none.jsonl"))
  m.load()
  assert m.visits == []


def test_no_turn_teaches_nothing():
  lane = new_lane()
  drive(lane, change_at=150., turn=False)
  assert lane.memory.visits == []


def test_a_point_without_a_fix_goes_through_the_file():
  v = Visit(RIGHT, [[-100., math.nan, math.nan, math.nan, 0., 1, 0], [-95., 37., 127., 0., 0., 1, 0]], [])
  assert math.isnan(Visit.load(v.dump()).la[0]) and Visit.load(v.dump()).la[1] == 37.


def test_a_late_thread_says_nothing(monkeypatch):
  monkeypatch.setattr(lm, "_state", (2, True, 1, 100.))
  assert lm.state(100.2) == (2, True, 1) and lm.state(100.4) == (0, False, 0) and lm.state(99.) == (0, False, 0)


def test_the_setting():
  read = lambda v: lm.read_mode(SimpleNamespace(get=lambda key: v))
  assert [read(v) for v in (None, "", b"x", 0, "1", 2, 7)] == [lm.LOG, lm.LOG, lm.LOG, lm.OFF, lm.LOG, lm.ON, lm.LOG]
  assert lm.read_mode(None) == lm.LOG


class Messages(dict):
  """A SubMaster of real messages, one new set at each update."""

  def __init__(self):
    super().__init__({k: getattr(log.Event.new_message(**{k: log.Event.new_message().init(k)}), k) for k in
                      ("carState", "carControl", "controlsState", "gpsLocationExternal", "equinoxNavi")})
    md = log.Event.new_message().init("modelV2")
    for name, n in (("laneLines", 4), ("roadEdges", 2)):
      for i, line in enumerate(md.init(name, n)):
        line.y = [(-5.2, -1.7, 1.7, 5.2)[i] if n == 4 else (-9., 9.)[i]] * 33
    md.laneLineProbs = [.9] * 4
    md.meta.laneChangeState = "laneChangeStarting"
    self["modelV2"] = md
    self.updated, self.recv_time = {}, dict.fromkeys(self, 0.)

  def update(self, timeout):
    self.updated, self.recv_time = dict.fromkeys(self, True), dict.fromkeys(self, lm.time.monotonic())


def test_the_thread_reads_real_messages_and_the_setting():
  lane, seen = new_lane(), []
  whole = lane.update
  lane.update = lambda s: (whole(s), seen.append(s))
  assert record(Messages(), "gpsLocationExternal", lane, SimpleNamespace(get=lambda key: 2), frames=5) == 0
  assert len(seen) == 5 and lane.mode == lm.ON and seen[0].lane_change == 2 and len(seen[0].lines) == 4
  assert record(Messages(), "gpsLocationExternal", lane, SimpleNamespace(get=lambda key: 0), frames=5) == 0
  assert len(seen) == 5                      # off: nothing is looked at


def test_the_thread_stops_after_repeated_errors_and_never_raises(monkeypatch):
  monkeypatch.setattr(lm.time, "sleep", lambda s: None)

  class Broken:
    def update(self, timeout):
      raise OSError("disk full")
  assert record(Broken(), "gpsLocationExternal", new_lane()) == lm.ERRORS_MAX
  assert lm.state(lm.time.monotonic()) == (0, False, 0)

  def broken(**kw):
    raise OSError("no memory")
  monkeypatch.setattr(lm, "LaneMemory", broken)      # the comma 3 has the messages and would go on for good
  lm.recorder()          # whatever this machine lacks (messages, params, files): no exception comes out


# *** the notice before the place ***

def ahead_of(lane, side=RIGHT, **kw):
  """What laneMemoryAhead was, by the metres before the corner."""
  seen, update = [], lane.update

  def look(s):
    update(s)
    seen.append((s.dist, lane.ahead))
  lane.update = look
  drive(lane, side, start=(lane.t or 0.) + 100., **kw)
  lane.update = update
  return [d for d, a in seen if a == lm.GO[side]]


@pytest.mark.parametrize("side", [LEFT, RIGHT])
def test_the_notice_comes_4_s_before_the_place_and_goes_when_it_is_passed(side):
  lane = learned(side=side, mode=lm.ON, approve=True)
  first = place(lane).where["s"].min()
  shown = ahead_of(lane, side, blinker_at=0.)       # no blinker: nothing starts
  assert abs(max(shown) - (-first + lm.BEFORE_M + (lm.NOTICE_S - lm.NOTICE_ON_S) * V)) < 6. and min(shown) > lm.TURN_DIST_MIN
  assert "start" not in names(lane)


def test_no_notice_without_the_setting_or_the_approval():
  assert not ahead_of(learned(mode=lm.LOG, approve=True), blinker_at=0.)
  assert not ahead_of(learned(mode=lm.ON), blinker_at=0.)


@pytest.mark.parametrize("kw", [{"speed": 3.}, {"cancel": True}, {"gps": False}, {"aside": 40.}])
def test_no_notice_where_the_blinker_would_start_nothing(kw):
  assert not ahead_of(learned(mode=lm.ON, approve=True), blinker_at=0., **kw)


def test_the_notice_ends_with_the_change():
  lane = learned(mode=lm.ON, approve=True)
  shown = ahead_of(lane, blinker_at=180.)
  sent = next(e["dist"] for e in lane.events if e["event"] == "start" and e["sent"])
  assert [e["sent"] for e in lane.events if e["event"] == "notice"] == [True]
  assert max(shown) > sent + 20. and sent - 3. < min(shown) <= sent + 1.


def test_no_second_notice_after_the_drivers_own_change():
  lane = learned(mode=lm.ON, approve=True)
  before = ahead_of(lane, blinker_at=0.)
  after = ahead_of(lane, change_at=175., blinker_at=176., by_hand=True, obeys=False, bsm=True)     # by hand, with the memory held back
  assert "start" not in names(lane) and min(before) < 145. and after and min(after) > 145.


def test_a_place_the_car_is_often_in_the_lane_of_waits_for_that_lane():
  lane = learned(mode=lm.ON, approve=True)
  place(lane).counts[ALREADY] = place(lane).counts[MOVED]
  assert not ahead_of(lane, blinker_at=0., lane_open=lambda left_m: False)
  lane = learned(mode=lm.ON, approve=True)          # the lane opens only at the place itself: the notice comes before
  assert ahead_of(lane, blinker_at=0., lane_open=lambda left_m: False)


def test_a_moment_without_steering_does_not_blink_the_notice_and_a_moment_with_a_place_does_not_show_it():
  lane, seen, update = learned(mode=lm.ON, approve=True), [], None
  update = lane.update

  def look(s):
    s.lat_active = not 180. < s.dist < 181.
    update(s)
    seen.append((s.dist, lane.ahead))
  lane.update = look
  drive(lane, start=lane.t + 100., blinker_at=0.)
  on = [a for d, a in seen if 170. < d < 200.]
  assert on and all(a == lm.GO[RIGHT] for a in on)
  lane = learned(mode=lm.ON, approve=True)
  seen, update2 = [], lane.update

  def once(s):
    s.lat_active = 180. < s.dist < 183.          # .3 s of it
    update2(s)
    seen.append(lane.ahead)
  lane.update = once
  drive(lane, start=lane.t + 100., blinker_at=0.)
  assert not any(seen)
