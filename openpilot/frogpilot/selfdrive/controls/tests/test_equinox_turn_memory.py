"""The remembered start of navigation turns (equinox_turn_memory.py)."""
import json
import math
import os
import tempfile
from types import SimpleNamespace

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.cereal import log
from openpilot.frogpilot.selfdrive.controls.lib import equinox_turn_memory as tm
from openpilot.frogpilot.selfdrive.controls.lib.equinox_desire import turn_start_m
from openpilot.frogpilot.selfdrive.controls.lib.equinox_turn_memory import LEFT, RIGHT, Memory, TurnMemory, record

DT, V = .05, 8.
LA, LO = 37., 127.
ROAD_M = 300.                    # from the start of the drive to where the car begins to turn


def drive(turns, side=RIGHT, nav=10., v=V, gps=True, error=2., aside=0., start=0., turn=True, info=None, latch=False, push_at=None, late=0.,
          deg=90., waited=None, blinker=False, steers=True, signal_at=None, alone=None, cancels=True, ahead=None):
  """One drive north. The car begins to turn after ROAD_M + late; the navigation's point lies nav metres further.
  latch: the turn desire starts when the memory says so. push_at: the driver pushes back this long after that [s].
  cancels: that ends the turn desire. deg: how far it turns. waited: a list for the metres left while the memory said to wait.
  alone: a list for the metres left while it said to start without the navigation; latch counts for that, too.
  ahead: one for the metres left while it only said that the corner comes.
  blinker: the driver's is on that side. signal_at: the turn desire starts so many metres before the turn, whatever the memory says.
  Returns the metres left to the turn at which the memory said to start."""
  sign, t, d, x, y, yaw, said, latched_t = 1. if side == RIGHT else -1., start, 0., 0., 0., 0., [], None
  while d < ROAD_M + 100.:
    left = ROAD_M + late - d
    curvature = sign / 10. if turn and left <= 0. and abs(yaw) < math.radians(deg) else 0.
    yaw += curvature * v * DT
    d += v * DT
    x, y, t = x + math.sin(yaw) * v * DT, y + math.cos(yaw) * v * DT, t + DT
    assert turns.out == (turns.go or turns.wait or turns.alone or turns.ahead) and (turns.go > 0) + (turns.wait > 0) + (turns.alone > 0) <= 1
    if turns.ahead:
      assert turns.ahead == tm.AHEAD[side] and turns.left > 0. and blinker and not turns.go and not turns.wait
      if ahead is not None:
        ahead.append(left)
    if turns.alone:
      assert turns.alone == tm.ALONE[side] and alone is not None
      alone.append(left)
      if latch and latched_t is None:
        latched_t = t
    if turns.wait and waited is not None:
      assert turns.wait == tm.WAIT[side]
      waited.append(left)
    if turns.go:
      said.append(left)
      if latch and latched_t is None:
        latched_t = t
    if signal_at is not None and latched_t is None and left <= signal_at:
      latched_t = t
    gone = cancels and push_at is not None and latched_t is not None and t - latched_t - push_at >= .3
    dist = ROAD_M + nav - d
    push = push_at is not None and latched_t is not None and 0. <= t - latched_t - push_at < .4
    fix = tm.Gps(t=t, la=LA + (y - v * tm.GPS_DELAY_S * math.cos(yaw)) / tm.M_PER_DEG,
                 lo=LO + (x + aside - v * tm.GPS_DELAY_S * math.sin(yaw)) / (tm.M_PER_DEG * math.cos(math.radians(LA))),
                 error=error, ok=True, speed=v, bearing=math.degrees(yaw) % 360.) if gps else None
    turns.update(SimpleNamespace(t=t, when=int(t), v=v, curvature=curvature, pressed=push, torque=2. * sign if push else 0.,
                                 latched=tm.START[side] if latched_t is not None and left > -15. and not gone else 0,
                                 blinker=tm.START[side] if blinker else 0, steers=steers,
                                 info=((1 if side == LEFT else 2) if info is None else info) if dist > 0. else 0, dist=max(dist, 0.), gps=fix))
  return said


def new(path=None, mode=tm.ON):
  events = []
  q = TurnMemory(path, log=lambda line: events.append(json.loads(line)), mode=mode)
  q.events = events
  return q


def again(turns, **kw):
  """The next drive: the clock goes on, what the module kept of the road does not."""
  turns.events.clear()
  return drive(turns, start=turns.t + 100., **kw)


def learned(n=2, **kw):
  turns = new()
  for _ in range(n):
    again(turns, **kw) if turns.t is not None else drive(turns, **kw)
  return turns


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("nav", [-10., 10., 30.])
def test_a_corner_is_learned_where_the_car_turned(side, nav):
  turns = learned(3, side=side, nav=nav)
  assert len(turns.memory.corners) == 1
  c = turns.memory.corners[0]
  assert c.ready and c.side == side and abs(c.nav - nav) < 3. and c.spread < 1.
  assert abs((c.la - LA) * tm.M_PER_DEG - ROAD_M) < 3.


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("nav", [10., 25., 35.])
def test_it_says_when_from_the_second_turn_on(side, nav):
  turns = learned(1, side=side, nav=nav)
  assert not again(turns, side=side, nav=nav)                 # once is not enough
  said = again(turns, side=side, nav=nav)
  assert abs(max(said) - min(tm.lead_m(V), turn_start_m(V, right=side == RIGHT) + tm.SOONER_MAX_M - nav)) < 3. and min(said) > -tm.LATE_M - 3.
  e = turns.events[-1]
  assert e["event"] == "turn" and e["turns"] == 2 and abs(e["off"]) < 2. and e["said"] > 6. and not e["used"] and e["learned"]


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("nav", [-10., 10., 40.])
def test_never_much_sooner_than_the_navigations_distance(side, nav):
  turns = learned(3, side=side, nav=nav)
  said = again(turns, side=side, nav=nav)
  assert max(said) + nav < turn_start_m(V, right=side == RIGHT) + tm.SOONER_MAX_M + 1.


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("further, known", [(6., True), (15., False), (-6., True), (-15., False)])
def test_the_navigations_point_has_to_lie_where_it_lay(side, further, known):
  """15 m elsewhere: the place it remembers is as doubtful as the point (0000005e 1337 s)."""
  turns = learned(3, side=side, nav=40.)
  assert bool(again(turns, side=side, nav=40. + further)) == known
  assert (turns.events[-1]["turns"] == 3) == known


# *** waiting for the corner ***

@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("nav", [-10., 10., 30.])
def test_the_turn_waits_until_the_corner_is_close(side, nav):
  turns = learned(1, side=side, nav=nav)
  waited = []
  again(turns, side=side, nav=nav, waited=waited)
  assert not waited                                           # once is not enough
  said = again(turns, side=side, nav=nav, waited=waited)
  assert abs(min(waited) - tm.lead_m(V) - tm.WAIT_MARGIN_M) < 3. and max(waited) > tm.NAV_MAX_M - 35.
  assert not said or max(said) < min(waited)


@pytest.mark.parametrize("why", [{"gps": False}, {"error": 20.}, {"aside": 60.}, {"info": 0}, {"info": 1}, {"info": 3}, {"nav": 50.}])
def test_a_doubtful_corner_holds_nothing(why):
  waited = []
  again(learned(3, nav=35.), nav=35., waited=waited)
  assert waited
  waited.clear()
  again(learned(3, nav=35.), waited=waited, **{"nav": 35., **why})
  assert not waited


@pytest.mark.parametrize("mode", [tm.LOG, tm.OFF])
def test_only_when_on_it_holds_a_turn(mode):
  turns, waited = learned(3), []
  turns.mode = mode
  again(turns, waited=waited)
  assert not waited


# *** one long turn ***

@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("deg", [90., 110., 135., 180.])
def test_a_long_turn_is_one_corner(side, deg):
  """The navigation often has its next point there already: another one shows up in the middle of the turn."""
  turns = new()
  whole = turns.update

  def two_points(s):
    if s.dist <= 0.:
      s.info, s.dist = (1 if side == LEFT else 2), 25.
    whole(s)
  turns.update = two_points
  drive(turns, side=side, nav=2., deg=deg)
  assert len(turns.memory.corners) == 1 and [e["event"] for e in turns.events] == ["turn"]


@pytest.mark.parametrize("straight, turns_made", [(4., 1), (25., 2)])
def test_two_turns_with_straight_road_between(straight, turns_made):
  turns = new()
  whole, seen = turns.update, []

  def bent(s):                         # 60 deg to the right, straight on, 60 deg more
    d = len(seen) * V * DT - ROAD_M
    seen.append(d)
    arc = 10. * math.radians(60.)
    s.curvature = .1 if 0. <= d < arc or arc + straight <= d < 2. * arc + straight else 0.
    if d > arc:
      s.info, s.dist = 2, max(arc + straight + 5. - d, 0.)
    whole(s)
  turns.update = bent
  drive(turns, nav=5.)
  assert len([e for e in turns.events if e["event"] == "turn"]) == turns_made


def test_second_halves_in_an_old_file_are_left_out():
  q = {"v": 1, "side": RIGHT, "when": 100, "la": LA, "lo": LO, "h": 0., "nav": 10.}
  far = {**q, "la": LA + 12. / tm.M_PER_DEG}
  read = lambda *lines: (m := Memory(None), m.set([json.dumps(x) for x in lines]), [len(c.turns) for c in m.corners])[-1]
  assert read(q, {**far, "when": 104}) == [1]
  assert read(q, {**far, "when": 110}) == [2]                             # another visit
  assert read(q, {**far, "when": 104, "one": 1}) == [2]                   # saved since: a turn of its own
  assert read(q, {**far, "when": 104, "side": LEFT}) == [1, 1]
  assert read(q, {**far, "when": 104}, {**far, "when": 108}) == [1]       # a third part


@pytest.mark.parametrize("mode", [tm.LOG, tm.OFF])
def test_only_when_on_it_says_so(mode):
  turns = learned(nav=35.)
  turns.mode = mode
  assert not again(turns, nav=35.)
  if mode == tm.LOG:
    assert turns.events[-1]["said"] > 10.                    # and it is written down


@pytest.mark.parametrize("why", [{"gps": False}, {"error": 20.}, {"aside": 60.}, {"info": 0}, {"info": 1}, {"info": 3}, {"nav": 60.}, {"v": 12.}])
def test_it_stays_silent(why):
  """No fix, a poor one, another road, no turn, the other side, a fork, another point of the navigation, too fast."""
  assert again(learned(3, nav=35.), nav=35.) and not again(learned(3, nav=35.), **{"nav": 35., **why})


def test_turns_that_do_not_agree_are_not_used():
  turns = learned(1)
  again(turns, late=20., nav=-10.)
  assert len(turns.memory.corners) == 1 and not turns.memory.corners[0].ready and not again(turns)


def test_the_middle_of_the_newest_turns():
  turns = learned(3)
  again(turns, late=15.)                                      # one that is off does not move the place
  assert abs(turns.memory.corners[0].place + 15.) < 3. and turns.memory.corners[0].ready
  for _ in range(tm.NEWEST + 2):
    again(turns)
  assert len(turns.memory.corners[0].turns) == tm.NEWEST


def test_corners_far_away_cost_nothing(monkeypatch):
  turns = learned(2, nav=35.)
  for i in range(1, 300):
    turns.memory._file({"v": 1, "side": RIGHT, "when": 0, "la": LA + i * .003, "lo": LO, "h": 0., "nav": 10.})
  looked, whole = [], tm._seen_from
  monkeypatch.setattr(tm, "_seen_from", lambda *a: (looked.append(1), whole(*a))[1])
  assert len(turns.memory.corners) == 300 and again(turns, nav=35.)
  assert len(looked) < 500                     # one corner on some 300 frames, not 300 corners


def test_no_turn_teaches_nothing():
  turns = new()
  drive(turns, turn=False)
  assert not turns.memory.corners and not turns.events


@pytest.mark.parametrize("side", [LEFT, RIGHT])
def test_pushing_back_forgets_the_corner(side):
  turns = learned(3, side=side, nav=33.)
  assert again(turns, side=side, nav=33., latch=True, push_at=.3)
  assert turns.events[0] == {**turns.events[0], "event": "forgot", "why": "pushed back"} and not turns.memory.corners[0].ready


def test_a_turn_it_started_is_not_learned_from():
  """Else the place would move towards the car, turn by turn."""
  turns = learned(3, nav=40.)
  again(turns, nav=40., latch=True)
  assert turns.events[-1]["used"] and not turns.events[-1]["learned"] and len(turns.memory.corners[0].turns) == 3


def test_no_turn_after_it_started_one_forgets_the_corner():
  turns = learned(3, nav=40.)
  again(turns, nav=40., latch=True, turn=False)
  assert [e["why"] for e in turns.events] == ["no turn"] and not turns.memory.corners


def test_a_gap_drops_the_way_but_not_the_corners():
  turns = learned()
  turns.update(SimpleNamespace(t=turns.t + 5., when=0, v=0., curvature=0., pressed=False, torque=0., latched=0, info=0, dist=0., gps=None))
  assert len(turns.memory.corners) == 1 and len(turns.road) == 1 and not turns.fixes


def test_the_lead_grows_with_the_speed():
  assert [tm.lead_m(v) for v in (-1., 0., 5., 100.)] == [tm.LEAD_MIN_M, tm.LEAD_MIN_M, 22., tm.LEAD_MAX_M]


# *** files and the thread ***

def test_the_file_survives_a_cut_line_and_stays_small(monkeypatch):
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "new", "corners.jsonl")      # the folder is made
    drive(new(path))
    with open(path) as f:
      line = f.read()
    with open(path, "ab") as f:
      f.write(b'{"v":1}\n[]\n{"v":1,"side":"right","la":NaN,"lo":1,"h":1,"nav":null}\n{"v":1,"side":"ri\xff\x00')
    turns = new(path)
    turns.memory.load()
    assert len(turns.memory.corners) == 1
    drive(turns)
    m = Memory(path)
    m.load()
    assert len(m.corners[0].turns) == 2 and m.corners[0].ready
    monkeypatch.setattr(tm, "LINES_MAX", 5)
    with open(path, "w") as f:
      f.write(line * 30)
    m.load()
    with open(path) as f:
      assert len(m.corners[0].turns) == 5 and f.read() == line * 5


def test_a_forgotten_corner_stays_forgotten_after_a_restart():
  with tempfile.TemporaryDirectory() as folder:
    turns = new(os.path.join(folder, "corners.jsonl"))
    for _ in range(3):
      again(turns, nav=40.) if turns.t is not None else drive(turns, nav=40.)
    again(turns, nav=40., latch=True, turn=False)
    m = Memory(turns.memory.path)
    m.load()
    assert m.corners == []


def test_no_file_is_an_empty_memory():
  m = Memory(os.path.join(tempfile.gettempdir(), "no such folder", "none.jsonl"))
  m.load()
  assert m.corners == []


def test_a_late_thread_says_nothing(monkeypatch):
  monkeypatch.setattr(tm, "_state", (2, 15., 100.))
  assert tm.state(100.2) == (2, 15.) and tm.state(100.4) == (0, 0.) and tm.state(99.) == (0, 0.)


def test_the_setting():
  read = lambda v: tm.read_mode(SimpleNamespace(get=lambda key, return_default: v))
  assert [read(v) for v in (None, "", b"x", 0, "1", 2, 7)] == [tm.LOG, tm.LOG, tm.LOG, tm.OFF, tm.LOG, tm.ON, tm.LOG]
  assert tm.read_mode(None) == tm.LOG


def test_auto_is_what_was_decided(monkeypatch, tmp_path):
  monkeypatch.setattr(tm, "LOG_DIR", str(tmp_path))
  read = lambda: tm.read_mode(SimpleNamespace(get=lambda key, return_default: tm.AUTO))
  assert read() == tm.LOG                                     # nothing decided yet
  for on, mode in ((True, tm.ON), (False, tm.LOG)):
    (tmp_path / "auto_switch.json").write_text(json.dumps({"turns": {"on": on, "gen": 3}}))
    assert read() == mode


# *** for equinox_auto_switch.py: metres before the turn its signal came, and would have come with the memory ***

def logged(**kw):
  """The turn's line at a corner turned twice before, in Log Only."""
  turns = learned(2, nav=kw.get("nav", 10.))
  turns.mode, turns.gen = tm.LOG, 7
  again(turns, **{"blinker": True, **kw})
  e = turns.events[-1]
  assert (e["event"], e["turns"], e["mode"], e["gen"]) == ("turn", 2, tm.LOG, 7)
  return e


def test_a_late_signal_would_have_come_at_the_corner():
  e = logged(signal_at=3.)
  assert abs(e["sig"] - 3.) < 1.5 and abs(e["would"] - e["said"]) < 1. and e["would"] > 10. and e["blink"]


def test_no_signal_at_all():
  e = logged()
  assert e["sig"] is None and e["would"] > 10.


def test_a_signal_too_early_would_have_waited():
  e = logged(signal_at=70., nav=10.)
  assert e["sig"] > 65. and 10. < e["would"] < 45.


@pytest.mark.parametrize("kw", [{"blinker": False}, {"steers": False}])
def test_the_drivers_own_turn_is_told_apart(kw):
  e = logged(signal_at=3., **kw)
  assert not e["blink"] and e["would"] == e["sig"]


def test_with_the_memory_on_there_is_only_what_was():
  turns = learned(2, nav=30.)
  again(turns, nav=30., blinker=True, latch=True)
  e = turns.events[-1]
  assert e["used"] and e["sig"] > 10. and "would" not in e and e["mode"] == tm.ON


class Messages(dict):
  """A SubMaster of real messages, one new set at each update."""

  def __init__(self):
    super().__init__({k: getattr(log.Event.new_message(**{k: log.Event.new_message().init(k)}), k) for k in
                      ("carState", "controlsState", "gpsLocationExternal", "equinoxNavi", "equinoxModel")})
    self["equinoxModel"].equinoxTurnLatched = 2
    self.updated, self.recv_time = {}, dict.fromkeys(self, 0.)

  def update(self, timeout):
    self.updated, self.recv_time = dict.fromkeys(self, True), dict.fromkeys(self, tm.time.monotonic())


def test_the_thread_reads_real_messages_and_the_setting():
  turns, seen = new(mode=tm.LOG), []
  whole = turns.update
  turns.update = lambda s: (whole(s), seen.append(s))
  assert record(Messages(), "gpsLocationExternal", turns, SimpleNamespace(get=lambda key, return_default: 2), frames=5) == 0
  assert len(seen) == 5 and turns.mode == tm.ON and seen[0].latched == 2
  assert record(Messages(), "gpsLocationExternal", turns, SimpleNamespace(get=lambda key, return_default: 0), frames=5) == 0
  assert len(seen) == 5                      # off: nothing is looked at


def test_the_message_has_the_fields():
  navi = log.Event.new_message().init("equinoxNavi")
  navi.turnMemoryStart, navi.turnMemoryDist = 2, 15.
  assert (navi.turnMemoryStart, navi.turnMemoryDist) == (2, 15.)


def test_the_thread_stops_after_repeated_errors_and_never_raises(monkeypatch):
  monkeypatch.setattr(tm.time, "sleep", lambda s: None)

  class Broken:
    def update(self, timeout):
      raise OSError("disk full")
  assert record(Broken(), "gpsLocationExternal", new()) == tm.ERRORS_MAX
  assert tm.state(tm.time.monotonic()) == (0, 0.)

  def broken(**kw):
    raise OSError("no memory")
  monkeypatch.setattr(tm, "TurnMemory", broken)      # the comma 3 has the messages and would go on for good
  tm.recorder()          # whatever this machine lacks (messages, params, files): no exception comes out


def test_a_bend_before_the_turn_is_not_its_start():
  turns = new()
  whole, seen = turns.update, []

  def bent(s):                         # the road goes 12 degrees to the right, 70 to 50 m before the turn
    d = len(seen) * V * DT
    seen.append(d)
    s.curvature += math.radians(12.) / 20. if ROAD_M - 70. < d <= ROAD_M - 50. else 0.
    whole(s)
  turns.update = bent
  drive(turns, nav=5.)
  assert len(turns.memory.corners) == 1 and abs(turns.memory.corners[0].nav - 5.) < 4.


# ── a known corner without a navigation turn: the driver's blinker ──

def without(turns, **kw):
  """The next drive without an instruction. Returns the metres left while it said to start."""
  out = []
  assert again(turns, **{"info": 0, "blinker": True, "alone": out, **kw}) == []
  return out


@pytest.mark.parametrize("side", [LEFT, RIGHT])
def test_the_blinker_starts_a_known_corner_without_the_navigation(side):
  out = without(learned(side=side), side=side)
  assert abs(out[0] - tm.lead_m(V)) < 3. and out[-1] < 0.


@pytest.mark.parametrize("kw", [{"blinker": False}, {"steers": False}, {"v": 12.}, {"error": 20.}, {"gps": False}, {"aside": 25.}])
def test_without_the_navigation_it_needs_all_of_these(kw):
  assert without(learned(), **kw) == []


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("mode", [tm.LOG, tm.ON])
def test_on_the_way_to_a_known_corner_it_says_that_it_comes(side, mode):
  turns, ahead = learned(side=side), []
  turns.mode = mode
  without(turns, side=side, ahead=ahead)
  assert ahead[0] > 70. and ahead[-1] < 2. and all(a > b for a, b in zip(ahead, ahead[1:], strict=False))


@pytest.mark.parametrize("kw", [{"blinker": False}, {"steers": False}, {"error": 20.}, {"gps": False}, {"aside": 25.}, {"info": 1, "nav": 130.}, {"v": 13.}])
def test_nothing_comes_without_these(kw):
  ahead = []
  without(learned(), ahead=ahead, **kw)
  assert ahead == []


def test_the_blinker_of_the_turn_just_made_does_not_tell_the_next_corner():
  def told(**kw):
    m, out = learned(side=LEFT), []
    m.blinker, m.blinker_yaw = 0, 0.
    without(m, side=LEFT, ahead=out, **kw)
    return out
  assert told()
  turns, out = learned(side=LEFT), []
  signal = turns._without_navigation

  def turned_before(s, dt):
    signal(s, dt)
    if turns.by_blinker is None or turns.by_blinker["start"] is None:
      turns.blinker_yaw = turns.yaw + 60.            # 60 deg to the left since it came on
  turns._without_navigation = turned_before
  starts = without(turns, side=LEFT, ahead=out)
  assert len(out) <= 1 and starts and abs(starts[0] - tm.lead_m(V)) < 3.     # (the first frame: it has just come on) the turn itself starts as ever


def test_a_corner_switched_off_without_the_navigation_is_not_announced():
  turns, ahead = learned(), []
  without(turns, latch=True, push_at=.3)
  without(turns, ahead=ahead)
  assert ahead == []


def test_one_turn_is_not_enough_without_the_navigation_either():
  assert without(learned(1)) == []


@pytest.mark.parametrize("mode", [tm.OFF, tm.LOG])
def test_only_when_on_it_starts_without_the_navigation(mode):
  turns = learned()
  turns.mode = mode
  assert without(turns) == []
  e = [q for q in turns.events if q["event"] == "alone"]
  assert len(e) == 1 and e[0]["end"] == "turned" and not e[0]["used"] and abs(e[0]["said"] - tm.lead_m(V)) < 3.       # written down all the same


@pytest.mark.parametrize("info", [1, 2, 3, 4])
def test_an_instruction_further_on_keeps_it_out(info):
  """130 m further on the navigation turns, or forks: the blinker may be for that."""
  out = []
  again(learned(), info=info, nav=130., blinker=True, alone=out)
  assert out == []


@pytest.mark.parametrize("how", [{"push_at": .3}, {"turn": False}])
def test_a_wrong_start_ends_it_for_that_corner_only_without_the_navigation(how, tmp_path):
  path = str(tmp_path / "corners.jsonl")
  turns = new(path)
  drive(turns)
  again(turns)
  assert without(turns, latch=True, **how)
  assert [q["event"] for q in turns.events][:1] == ["alone"] and turns.events[0]["end"] == ("pushed back" if "push_at" in how else "no turn")
  after = new(path)                          # after a restart, too
  after.memory.load()
  after.t = turns.t
  for q in (turns, after):
    assert without(q) == []
    assert again(q)                          # with the navigation it is known as before
    assert without(q) == []
    again(q)
    assert without(q)                        # two more turns there bring it back


def test_the_hand_still_unwinding_the_turn_before_is_no_refusal():
  for far, comes in ((60., True), (15., False)):
    turns = learned()
    whole = turns.update

    def unwind(s, whole=whole, turns=turns, far=far):
      left = (turns.by_blinker or {"at": 1e9})["at"] - turns.d
      if far - 3. < left < far:
        s.pressed, s.torque = True, 1.5
      whole(s)
    turns.update = unwind
    out = without(turns)
    assert out and (out[-1] < 0.) == comes


def test_a_push_that_does_not_end_the_turn_is_no_wrong_start():
  turns = learned()
  assert without(turns, latch=True, push_at=.3, cancels=False)
  assert turns.events[0]["end"] == "turned" and turns.events[0]["used"] and without(turns)


def test_an_older_version_leaves_the_new_line_out():
  turns = learned()
  lines = [json.dumps(q) for q in turns.memory.corners[0].turns]
  c = turns.memory.corners[0]
  line = json.dumps({"v": tm.VERSION_ALONE, "side": c.side, "when": 1, "la": c.la, "lo": c.lo, "h": c.h, "why": "no turn"})
  assert tm.VERSION_ALONE != tm.VERSION      # which is all it looks at
  m = Memory(None)
  m.set(lines + [line])
  assert len(m.corners) == 1 and len(m.corners[0].turns) == 2 and not m.corners[0].alone


def test_a_turn_started_without_the_navigation_is_not_learned_from():
  turns = learned()
  before = len(turns.memory.corners[0].turns)
  again(turns, nav=-25., blinker=True, latch=True, alone=[])        # the point 25 m before the turn: then there is no instruction
  assert any(q["event"] == "alone" and q["used"] for q in turns.events)
  assert len(turns.memory.corners[0].turns) == before and len(turns.memory.corners) == 1


def test_two_known_corners_one_after_the_other_are_two_turns():
  """0000006c, 2026-12-31: two lefts 55 m apart, the blinker on all the way. The second is not looked at before the first is made."""
  turns = learned(side=LEFT)
  c = turns.memory.corners[0]
  north = (c.la + 50. / tm.M_PER_DEG, c.lo - 20. / (tm.M_PER_DEG * math.cos(math.radians(LA))))
  for _ in range(2):                         # another known corner, seen at the end of the first turn
    turns.memory.add({"v": 1, "side": LEFT, "when": 1, "la": c.la, "lo": north[1], "h": 300., "nav": 10., "one": 1})
  assert len(turns.memory.corners) == 2
  out = without(turns, side=LEFT, latch=True)
  e = [q for q in turns.events if q["event"] == "alone"]
  assert out and len(e) >= 1 and e[0]["end"] == "turned" and e[0]["used"]


TestEquinoxTurnMemory = pytest.collect(globals())
