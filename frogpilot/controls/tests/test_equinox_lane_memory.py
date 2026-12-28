import json
import math
import os
import tempfile
from types import SimpleNamespace

import pytest

from openpilot.frogpilot.controls.lib import equinox_lane_memory as lm
from openpilot.frogpilot.controls.lib.equinox_lane_memory import LEFT, RIGHT, LaneMemory, Memory, Visit, record

DT, V = .05, 10.                 # 10 m/s
LA, LO = 37., 127.
CORNER_M = 400.                  # from the start of the drive to the corner


class Line:
  def __init__(self, y):
    self.y = [y] * 33


def drive(lane, side=RIGHT, change_at=None, blinker_at=180., lane_open=lambda left_m: True, dist_error=0., aside=0., gps=True, by_hand=False, turn=True,
          bsm=False, speed=V, start=0., cancel=False):
  """One drive north to a corner. *_at: metres before it. Returns the time it ended."""
  sign = 1. if side == RIGHT else -1.
  t, d, x, yaw = start, 0., 0., 0.
  while d < CORNER_M + 60.:
    left_m = CORNER_M - d
    changing = change_at is not None and change_at - 30. < left_m <= change_at
    # a lane is 3 m: 30 m of road, a gentle S of the wheels
    curvature = 0.
    if changing:
      curvature = sign * (12. / 900. if left_m > change_at - 15. else -12. / 900.)
    if turn and left_m <= 0. and abs(yaw) < math.pi / 2:
      curvature = sign / 10.
    yaw += curvature * speed * DT
    d += speed * DT
    x += math.sin(yaw) * speed * DT
    t += DT
    opened = lane_open(left_m)
    over = change_at is not None and left_m <= change_at - 15.
    edge = 5. if opened and not over else 1.
    mid = 0.
    if changing:        # the lines go by: the car nears the line, then the next lane's lines are its own
      mid = sign * (-1.5 if left_m > change_at - 15. else 1.5) * (1. - abs(left_m - change_at + 15.) / 15.)
    lines = [Line(-1.8 + mid - edge), Line(-1.8 + mid), Line(1.8 + mid), Line(1.8 + mid + edge)]
    on = 0. < left_m <= blinker_at
    dist = max(left_m + dist_error, 0.)
    fix = lm.Gps(t=t, la=LA + d / lm.M_PER_DEG, lo=LO + (x + aside) / (lm.M_PER_DEG * math.cos(math.radians(LA))), error=2., ok=True, speed=speed,
                 bearing=math.degrees(yaw) % 360.) if gps else None
    lane.update(SimpleNamespace(
      t=t, when=0, v=speed, curvature=curvature, left=on and side == LEFT, right=on and side == RIGHT, left_bsm=bsm, right_bsm=bsm, pressed=False,
      lat_active=True, lane_change=(2 if left_m > change_at - 25. else 3) if changing and not by_hand else 0, lines=lines, probs=[0., .9, .9, 0.],
      edges=[Line(-1.8 + mid - edge), Line(1.8 + mid + edge)], atc_type=f"atc {side}" + (" canceled" if cancel else "") if left_m > 0. else "none",
      info=(1 if side == LEFT else 2) if left_m > 0. else 0, dist=dist, gps=fix))
  return t


def new_lane(path=None):
  events = []
  q = LaneMemory(path, log=lambda line: events.append(json.loads(line)))
  q.events = events
  return q


def woulds(lane):
  return [w["is"] for e in lane.events if e["event"] == "turn" for w in e["woulds"]]


def again(lane, **kw):
  """The next drive: the clock goes on, what the module kept of the road does not."""
  drive(lane, start=lane.t + 100., **kw)


OPENS = {"lane_open": lambda left_m: left_m < 155.}         # a turn lane that opens 155 m before the corner


def test_right_learns_from_one_visit():
  lane = new_lane()
  drive(lane, change_at=150.)
  assert woulds(lane) == []
  assert [c["by"] for c in lane.memory.visits[0].changes] == ["car"]
  again(lane, change_at=150.)
  assert woulds(lane) == ["right"]
  assert 125. <= [w["at"] for e in lane.events if e["event"] == "turn" for w in e["woulds"]][0] <= 190.


def test_right_by_hand_is_learned():
  lane = new_lane()
  drive(lane, change_at=150., by_hand=True)
  assert [c["by"] for c in lane.memory.visits[0].changes] == ["hand"]


def test_right_without_a_lane_says_nothing():
  lane = new_lane()
  drive(lane, change_at=150.)
  again(lane, lane_open=lambda left_m: False)
  assert woulds(lane) == []
  assert [e["event"] for e in lane.events] == ["turn", "pass", "turn"]
  assert lane.events[1]["met"]["lane"] == 0. and min(v for k, v in lane.events[1]["met"].items() if k != "lane") > .5


def test_a_turn_signal_at_a_remembered_place_counts_as_wrong_and_is_unlearned():
  lane = new_lane()
  drive(lane, change_at=150.)
  again(lane)
  assert woulds(lane) == ["wrong"]
  again(lane)
  again(lane)
  assert woulds(lane)[-1] != "right"
  n = len(woulds(lane))
  again(lane)                       # 1 of 4 changed lanes by now
  assert len(woulds(lane)) == n


def test_left_needs_two_visits_and_an_opening_lane():
  lane = new_lane()
  drive(lane, side=LEFT, change_at=150., **OPENS)
  again(lane, side=LEFT, change_at=150., **OPENS)
  assert woulds(lane) == []
  again(lane, side=LEFT, change_at=150., **OPENS)
  assert woulds(lane) == ["right"]


def test_left_with_a_lane_there_all_along_is_never_used():
  lane = new_lane()
  for i in range(4):
    drive(lane, side=LEFT, change_at=150., start=i * 1000.)
  assert woulds(lane) == []


def test_left_says_nothing_when_the_car_is_in_the_turn_lane_already():
  lane = new_lane()
  for i in range(3):
    drive(lane, side=LEFT, change_at=150., start=i * 1000., **OPENS)
  n = len(woulds(lane))
  # it is beside open road (the oncoming lanes) from the start: nothing opens
  again(lane, side=LEFT)
  assert len(woulds(lane)) == n
  assert lane.events[-2]["event"] == "pass" and lane.events[-2]["met"]["was_close"] == 0. and "lane" not in lane.events[-2]["met"]


def test_left_the_way_the_car_took_counts_when_the_camera_missed_it():
  lane = new_lane()
  for i in range(3):
    drive(lane, side=LEFT, change_at=150., start=i * 1000., **OPENS)
  first, second = lane.memory.visits[0], lane.memory.visits[1]
  second.changes = []
  lane.memory.cache = {}
  assert lane.memory.judge(first, first.changes[0]) == (3, 0)
  straight = LaneMemory(None)
  drive(straight, side=LEFT, **OPENS)
  lane.memory.visits.append(straight.memory.visits[0])
  lane.memory.cache = {}
  assert lane.memory.judge(first, first.changes[0]) == (3, 1)


@pytest.mark.parametrize("kw", [{"bsm": True}, {"speed": 3.}, {"dist_error": -120.}, {"gps": False}, {"cancel": True}, {"blinker_at": 0.}])
def test_nothing_without_every_condition(kw):
  lane = new_lane()
  drive(lane, change_at=150.)
  lane.events.clear()
  again(lane, **kw)
  assert not any(e["event"] == "would" for e in lane.events)


def test_another_road_or_side_is_not_the_place():
  lane = new_lane()
  drive(lane, change_at=150.)
  lane.events.clear()
  again(lane, aside=40.)
  again(lane, side=LEFT, **OPENS)
  assert not any(e["event"] == "would" for e in lane.events)


def test_no_turn_teaches_nothing():
  lane = new_lane()
  drive(lane, change_at=150., turn=False)
  assert lane.memory.visits == []


def test_a_gap_drops_the_road_behind():
  lane = new_lane()
  drive(lane, change_at=150.)
  lane.t -= 50.
  again(lane, change_at=150.)
  assert woulds(lane) == ["right"]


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
    write(line + line[:200] + "\n" + '{"v":0}\n' + "[]\n")
    assert len(load()) == 1 and load()[0].dump() + "\n" == line
    monkeypatch.setattr(lm, "VISITS_MAX", 8)
    write(line * 30)
    assert len(load()) == 8 and len(read().splitlines()) == 8


def test_left_is_scored_against_all_the_earlier_ways_not_only_the_one_that_made_the_place():
  def way(sideways, change=False):
    """A visit whose way moves this far to the right [m] over the 25 m after the place, 100 m before the corner."""
    points = [[s, LA + s / lm.M_PER_DEG, LO, 0., sideways / 25. if -100. < s <= -75. else 0., 1, 1] for s in range(-400, -10, 5)]
    where = [{"s": -100., "la": LA - 100. / lm.M_PER_DEG, "lo": LO, "h": 0., "by": "car"}] if change else []
    return Visit(LEFT, points, where)
  m = Memory(None)
  place = way(0., change=True)
  m.visits = [place, way(1.), way(1.1), way(.9)]
  c = place.changes[0]
  assert m.judge(place, c) == (4, 0)
  same, other = way(1.6), way(3.)
  assert lm.path_apart(same, -100., place, -100.) > lm.SAME_PATH_M      # it was called wrong against this one alone
  assert m.apart_from(same, place, c) < 1.
  assert m.apart_from(other, place, c) > lm.SAME_PATH_M                 # another lane is still another lane
  m.visits.append(other)                                                # and a visit that went elsewhere has no say
  m.cache = {}
  assert m.judge(place, c) == (4, 1) and m.apart_from(other, place, c) > lm.SAME_PATH_M


def test_a_line_after_a_power_cut_is_not_lost():
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "visits.jsonl")
    drive(new_lane(path), change_at=150.)
    with open(path, "ab") as f:
      f.write(b'{"v":1,"side":"ri\xff\x00')
    lane = new_lane(path)
    lane.memory.load()
    drive(lane, change_at=150.)
    m = Memory(path)
    m.load()
    assert len(m.visits) == 2


def test_a_change_long_after_is_early_not_right():
  lane = new_lane()
  drive(lane, change_at=190.)
  again(lane, change_at=110., blinker_at=230.)
  assert woulds(lane) == ["early"]


def test_no_file_is_an_empty_memory():
  m = Memory(os.path.join(tempfile.gettempdir(), "no such folder", "none.jsonl"))
  m.load()
  assert m.visits == []


def test_a_point_without_a_fix_goes_through_the_file():
  v = Visit(RIGHT, [[-100., math.nan, math.nan, math.nan, 0., 1, 0], [-95., 37., 127., 0., 0., 1, 0]], [])
  assert math.isnan(Visit.load(v.dump()).la[0]) and Visit.load(v.dump()).la[1] == 37.


def test_the_thread_stops_after_repeated_errors_and_never_raises(monkeypatch):
  monkeypatch.setattr(lm.time, "sleep", lambda s: None)

  class Broken:
    def update(self, timeout):
      raise OSError("disk full")
  assert record(Broken(), "gpsLocationExternal", None) == lm.ERRORS_MAX
  lm.recorder()          # whatever this machine lacks (messages, params): no exception comes out
