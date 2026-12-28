#!/usr/bin/env python3
"""Equinox custom: remembers, place by place, where the driver changes lanes before a navigation turn.

docs/equinox/lane_memory_design.md (2nd edition). A place is one stretch of road before one turn where the car really crossed a lane
line toward the turn. A place where that happened often enough is "ready". At a ready place it writes down where it would have started, and
every turn made shows whether that was right: RIGHT_NEEDED times in a row switch the place "on", by itself. With
EquinoxLaneMemory On, a place that is on stands in for the driver's push there: equinoxNavi.laneMemoryGo, taken by equinox_desire.py
with every other rule of a pushed lane change unchanged (blinker, blind spot, speed, 100 m to the turn, steering on). With Log
(the default) it only writes what it would have done.

Files in /data/log/equinox (the first two hold places the driver goes to: they stay on the device):

  lane_memory_visits2.jsonl  the approaches it learned from
  lane_memory_places.json    the ready places: right starts in a row, switched on or off
  lane_memory.jsonl          what happened, without coordinates: "notice" (a ready place was ahead), "start" (it started, or would have), "pass" (a ready place went by with
                             the blinker on, and why it did not), "turn" (the turn was made: was each start right, and how many in a row), "ready", "approved", "off"

It runs as a thread of equinox_nda, not as a process of its own: openpilot refuses to engage while a managed process that should run
does not (processNotRunning), and this must not be able to do that. If the thread stops, laneMemoryGo stays 0.
"""
import json
import math
import os
import time
from collections import Counter, deque
from types import SimpleNamespace

import numpy as np

from openpilot.frogpilot.controls.lib.equinox_desire import SideState

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
VISITS_PATH = os.path.join(LOG_DIR, "lane_memory_visits2.jsonl")
PLACES_PATH = os.path.join(LOG_DIR, "lane_memory_places.json")
LOG_PATH = os.path.join(LOG_DIR, "lane_memory.jsonl")
LOG_MAX_BYTES = 1024 * 1024
VISITS_MAX = 400          # approaches kept; the oldest go first
NEWEST = 40               # and only so many, the newest, are looked at for one turn
VERSION = 2

OFF, LOG, ON = 0, 1, 2    # EquinoxLaneMemory
LEFT, RIGHT = "left", "right"
SIDES = (LEFT, RIGHT)
SIGN = {LEFT: -1., RIGHT: 1.}      # curvature > 0 and y > 0 are to the right
GO = {LEFT: 1, RIGHT: 2}           # equinoxNavi.laneMemoryGo = equinox_desire BLINKER_LEFT / BLINKER_RIGHT

# *** a turn: the approaches that end at the same corner the same way ***
TURN_M, TURN_HEADING_DEG = 45., 40.

# *** a place: the changes that started close together before one turn ***
PLACE_JOIN_M, PLACE_LENGTH_M = 25., 45.
SIDE_M, HEADING_DEG = 15., 30.
BEFORE_M, AFTER_M = 25., 15.       # it counts from this far before its first change to this far after its last (AFTER 25: one wrong start)
MOVES_READY, SHARE_READY = 3, .75
RIGHT_NEEDED = 2                   # starts in a row, only written down, that were right: the place is switched on. One that was not: from 0 again
OWNER = "owner"                    # switched off by the owner: it stays off until the owner switches it on
NOT_SEEN_FOR_S = 90 * 86400.       # no change there for this long: the road may have changed
SAME_WAY_M = 1.5                   # an approach without a change that took the same way: the change is not needed there
                                   # (left by the home: 0.7..1.4 m; the right turns' other approaches: 2.6..4.2 m)

# *** a change that really crossed a line ***
SWING_M, SWING_GONE_M = 1.5, 1.    # the middle of the lane swings this far; less will do if the lane beside us is gone afterwards

# *** the start ***
BLINKER_S = .5
SPEED_MIN = 15 / 3.6
TURN_DIST_MIN, TURN_DIST_MAX = 100., 500.  # [m] to the navigation's point
DIST_MATCH_M = 50.                 # the place is this turn's: the navigation's distance fits the place's own
EDGE_M = 3.                        # right: the road goes on this far beyond our line, 1 s and 2 s ahead
LANE_FRAMES = 4
LANE_HOLD_M = 60.                  # the lane beside us, seen within the last metres, forgotten when a line is crossed
CROSSED_S = 1.                     # ... and not taken from SideState for a moment: it still follows the old lane's edge
GO_S = 1.5
AGAIN_M = 300.
NOTICE_S = 4.4                     # laneMemoryAhead comes this long, less NOTICE_ON_S, before the place: time to put the blinker on
NOTICE_LOOK_M = 200.
NOTICE_ON_S, NOTICE_OFF_S = .4, .5   # it has to last to be shown; a moment without steering or a fix does not end it
NOTICE_LANE_M = 20.                # where the car is often in the last lane already: the lane beside us, seen this lately

# *** what is kept of an approach ***
STEP_M = 5.
APPROACH_M = 500.
CORNER_CLEAR_M = 12.       # the turn itself is no part of the approach
AFTER_TURN_M = 30.         # nor is the way out of the turn before
EARLY_BLINKER_M = 60.      # an approach without the blinker by here teaches nothing
PATH_BEFORE_M, PATH_AFTER_M = 60., 60.

# *** the turn was made ***
POINT_M = 20.              # the instruction's distance came down to this
TURN_WITHIN_M = 80.        # and within this much road the car
TURN_DEG = 50.             # turned this far to that side

# *** was it right: the driver's own change started from this far before to this far after ***
MATCH_BEFORE_M, MATCH_AFTER_M = 12., 50.

# *** GPS ***
GPS_DELAY_S = .2           # the fix is this old when it comes (measured, 2026-12-28)
GPS_MAX_AGE_S = 1.
GPS_MAX_ERROR_M = 8.
# The receiver's own bearing, from this speed on; below it the last one is kept. The way from one fix to another 5 m on was tried
# first: 30 deg off in 4.2% of the fixes against 0.4% (drives 0000002d..57), and a lane change was filed under the wrong road.
HEADING_SPEED_MIN = 2.

GAP_S = .5                 # a longer step between model frames: what was being kept is dropped
LANE_JUMP_M = 1.5          # the lane lines move by a lane within a second: the car crossed one
JUMP_FRAMES = 20
JUMP_AGAIN_FRAMES = 120
M_PER_DEG = 111320.


def _wrap(deg):
  return (deg + 180.) % 360. - 180.


def _relative(la, lo, h, place):
  """The place as seen from (la, lo) with heading h [deg]: metres ahead, metres aside, degrees between the headings."""
  y = (place["la"] - la) * M_PER_DEG
  x = (place["lo"] - lo) * M_PER_DEG * np.cos(np.radians(place["la"]))
  r = np.radians(h)
  return x * np.sin(r) + y * np.cos(r), np.abs(x * np.cos(r) - y * np.sin(r)), np.abs(_wrap(h - place["h"]))


def _metres(a, b):
  return math.hypot((a[0] - b[0]) * M_PER_DEG, (a[1] - b[1]) * M_PER_DEG * math.cos(math.radians(a[0])))


class Visit:
  """One approach to a turn the car made: a point every STEP_M and the lane changes toward the turn."""
  KEYS = ("s", "la", "lo", "h", "th", "bl", "lane")

  def __init__(self, side, points, changes, when=0):
    self.side, self.when = side, when
    # s: metres before the corner (negative), la/lo NaN without a fix, h: heading [deg], th: heading by the wheels [rad],
    # bl: the blinker was on, lane: a lane beside us was seen
    p = np.array(points, float).reshape(-1, len(self.KEYS))
    for i, k in enumerate(self.KEYS):
      setattr(self, k, p[:, i])
    self.changes = changes     # [{"s", "la", "lo", "h", "by", "swing", "real"}]
    known = np.flatnonzero(~np.isnan(self.la))
    self.end = (float(self.la[known[-1]]), float(self.lo[known[-1]]), float(self.h[known[-1]])) if len(known) else None

  @property
  def moves(self):
    return [c for c in self.changes if c["real"]]

  def at(self, place):
    """Where on this approach the place lies [m, as s], or None."""
    ahead, aside, turn = _relative(self.la, self.lo, self.h, place)
    ok = (np.abs(ahead) < STEP_M) & (aside < SIDE_M) & (turn < HEADING_DEG)
    if not ok.any():
      return None
    k = int(np.argmin(np.where(ok, np.abs(ahead), np.inf)))
    return float(self.s[k] + ahead[k])

  def dump(self):
    num = lambda x, n: None if math.isnan(x) else round(float(x), n)
    points = [[num(a, 1), num(b, 7), num(c, 7), num(d, 1), num(e, 4), int(f), int(g)]
              for a, b, c, d, e, f, g in zip(*(getattr(self, k) for k in self.KEYS), strict=True)]
    return json.dumps({"v": VERSION, "side": self.side, "when": self.when, "points": points, "changes": self.changes}, separators=(",", ":"))

  @staticmethod
  def load(line):
    q = json.loads(line)
    if q["v"] != VERSION or q["side"] not in SIDES:
      raise ValueError("not a visit of this version")
    points = [[math.nan if x is None else float(x) for x in p] for p in q["points"]]
    changes = [{**{k: float(c[k]) for k in ("s", "la", "lo", "h")}, "by": str(c["by"]), "swing": float(c["swing"]), "real": bool(c["real"])}
               for c in q["changes"]]
    if not points or any(len(p) != len(Visit.KEYS) for p in points):
      raise ValueError("points")
    return Visit(q["side"], points, changes, int(q["when"]))


def path_apart(a, sa, b, sb):
  """How far apart, sideways [m], the two visits' ways grow around one place (at sa on a, sb on b). None: too little of them is known."""
  grid = np.arange(-PATH_BEFORE_M, PATH_AFTER_M + 1., STEP_M)
  xa, xb = sa + grid, sb + grid
  ok = (xa >= a.s[0]) & (xa <= a.s[-1]) & (xb >= b.s[0]) & (xb <= b.s[-1])
  if ok[:int(PATH_BEFORE_M / STEP_M)].sum() < 8 or ok.sum() < 14:
    return None
  d = (np.interp(xa, a.s, a.th) - np.interp(xb, b.s, b.th))[ok]
  return float(np.max(np.abs(np.cumsum(d - np.median(d[:7])) * STEP_M)))


MOVED, STAYED, ALREADY, LATE, UNCLEAR, ELSEWHERE = "moved", "stayed", "already", "late", "unclear", "elsewhere"


class Place:
  """Where lanes were changed before one turn, and what every approach to that turn did there."""

  def __init__(self, side, members, visits):
    self.side = side
    self.members = members                 # [(visit, change)]
    self.where = {k: np.array([c[k] for _, c in members]) for k in ("la", "lo", "h", "s")}
    self.labels = [self.label(v) for v in visits]
    self.counts = Counter(self.labels)
    self.last_move = max(v.when for v, _ in members)
    self.needless = self._needless(visits)

  @property
  def ready(self):
    yes, no = self.counts[MOVED], self.counts[STAYED]
    return yes >= MOVES_READY and yes / (yes + no) >= SHARE_READY and not self.needless

  @property
  def often_there(self):
    """The car is often in the lane already when it comes here (the right turn by the home: 7 of 10)."""
    return self.counts[ALREADY] >= self.counts[MOVED]

  def label(self, v):
    """Only an approach that had the blinker on and a lane beside it, and still had that lane afterwards, speaks against the place: one
    in the last lane already, as 7 of the 10 to the right turn by the home, says nothing about it."""
    a = np.stack([np.where((aside < SIDE_M) & (turn < HEADING_DEG), ahead, np.nan)
                  for ahead, aside, turn in (_relative(v.la, v.lo, v.h, c) for _, c in self.members)])
    on = (np.nanmin(np.where(np.isnan(a), np.inf, a), axis=0) < BEFORE_M) & (np.nanmax(np.where(np.isnan(a), -np.inf, a), axis=0) > -AFTER_M)
    if not on.any():
      return ELSEWHERE
    lo, hi = v.s[on].min(), v.s[on].max()
    if any(lo - 10. <= c["s"] <= hi + 10. for c in v.moves):
      return MOVED
    if v.lane[(v.s >= lo - 40.) & (v.s <= hi)].mean() < .1:
      return ALREADY
    if not (v.bl[on] > 0).any():
      return LATE
    after = (v.s > hi + 20.) & (v.s < hi + 50.)
    return STAYED if after.any() and v.lane[after].mean() > .3 else UNCLEAR

  def _needless(self, visits):
    """Approaches in the last lane already that took the very way of those that changed: the road leads there by itself."""
    same = other = 0
    for v, label in zip(visits, self.labels, strict=True):
      if label != ALREADY:
        continue
      q = []
      for m, c in self.members[-5:]:
        s = v.at(c)
        apart = path_apart(v, s, m, c["s"]) if s is not None else None
        if apart is not None:
          q.append(apart)
      if q:
        same, other = (same + 1, other) if np.median(q) <= SAME_WAY_M else (same, other + 1)
    return same > other

  def is_at(self, la, lo, h=None):
    c = self.where
    return bool(((np.hypot((c["la"] - la) * M_PER_DEG, (c["lo"] - lo) * M_PER_DEG * math.cos(math.radians(la))) < PLACE_JOIN_M) &
                 (np.abs(_wrap(c["h"] - h)) < HEADING_DEG)).any())


def group(side, visits):
  """The places of one turn, from the changes that really crossed a line."""
  out = []
  for v, c in sorted(((v, c) for v in visits for c in v.moves), key=lambda q: q[1]["s"]):
    for q in out:
      r = [_relative(c["la"], c["lo"], c["h"], e) for _, e in q]
      if (min(abs(a) for a, _, _ in r) <= PLACE_JOIN_M and max(abs(a) for a, _, _ in r) <= PLACE_LENGTH_M and
          r[0][1] < SIDE_M and r[0][2] < HEADING_DEG):
        q.append((v, c))
        break
    else:
      out.append([(v, c)])
  return [Place(side, sorted(q, key=lambda x: x[0].when), visits) for q in out]


class Memory:
  """The visits, by turn, and the places they make."""

  def __init__(self, path=VISITS_PATH):
    self.path = path
    self.visits = []
    self.turns = []          # [[visit]]
    self.places = []         # one list for each turn
    self.near = {}

  def load(self):
    if not self.path or not os.path.exists(self.path):
      return
    with open(self.path, encoding="utf8", errors="replace") as f:
      text = f.read()
    if text and not text.endswith("\n"):               # the power went off while a line was written: the next one starts its own
      with open(self.path, "a") as f:
        f.write("\n")
    lines, visits = text.splitlines(), []
    for line in lines:
      try:
        visits.append(Visit.load(line))
      except (ValueError, KeyError, TypeError):
        continue
    self.set(visits[-VISITS_MAX:])
    if len(lines) > VISITS_MAX * 5 // 4:
      tmp = self.path + ".tmp"
      with open(tmp, "w") as f:
        f.write("".join(v.dump() + "\n" for v in self.visits))
      os.replace(tmp, self.path)

  def set(self, visits):
    self.visits, self.turns = list(visits), []
    for v in self.visits:
      self._file(v)
    self.places = [self._places(t) for t in self.turns]
    self._index()

  def add(self, visit):
    self.visits = (self.visits + [visit])[-VISITS_MAX:]
    k = self._file(visit)
    if k is not None:
      if k == len(self.places):
        self.places.append([])
      self.places[k] = self._places(self.turns[k])
      self._index()
    if self.path:
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      with open(self.path, "a") as f:
        f.write(visit.dump() + "\n")

  def _file(self, visit):
    if visit.end is None:
      return None
    for k, t in enumerate(self.turns):
      if t[0].side == visit.side and _metres(visit.end, t[0].end) < TURN_M and abs(_wrap(visit.end[2] - t[0].end[2])) < TURN_HEADING_DEG:
        t.append(visit)
        del t[:-NEWEST]
        return k
    self.turns.append([visit])
    return len(self.turns) - 1

  @staticmethod
  def _places(turn):
    return group(turn[0].side, turn)

  def _index(self):
    """The changes of the ready places as arrays, for the look at every frame."""
    newest = max((v.when for v in self.visits), default=0.)
    for side in SIDES:
      ready = [p for ps in self.places for p in ps if p.side == side and p.ready and newest - p.last_move < NOT_SEEN_FOR_S]
      self.near[side] = SimpleNamespace(places=ready, which=np.array([i for i, p in enumerate(ready) for _ in p.members], int),
                                        **{k: np.concatenate([p.where[k] for p in ready]) if ready else np.zeros(0) for k in ("la", "lo", "h", "s")})

  def here(self, side, la, lo, h, dist, before=BEFORE_M, look=100.):
    """The ready place the car is at, on the way to this turn, or None. before: from how far before its first change on [m]."""
    n = self.near.get(side)
    if n is None or not n.places:
      return None
    ahead, aside, turn = _relative(la, lo, h, {"la": n.la, "lo": n.lo, "h": n.h})
    ok = (np.abs(ahead) < look) & (aside < SIDE_M) & (turn < HEADING_DEG) & (np.abs(dist - (ahead - n.s)) < DIST_MATCH_M)
    for i in np.unique(n.which[ok]):
      a = ahead[ok & (n.which == i)]
      if a.min() < before and a.max() > -AFTER_M:
        return n.places[i]
    return None


class Approvals:
  """What came of the starts of each ready place: [{side, la, lo, h, on, off, right, moves, starts, done}]. right: starts in a row that were
  only written down and were right."""

  def __init__(self, path=PLACES_PATH):
    self.path, self.list = path, []

  def load(self):
    try:
      with open(self.path, encoding="utf8") as f:
        q = json.load(f)
      self.list = [r for r in q if r["side"] in SIDES and all(math.isfinite(float(r[k])) for k in ("la", "lo", "h"))]
    except (OSError, TypeError, ValueError, KeyError):   # none, or not readable: nothing is approved
      self.list = []

  def find(self, place):
    return next((r for r in self.list if r["side"] == place.side and place.is_at(r["la"], r["lo"], r["h"])), None)

  def _record(self, place):
    r = self.find(place)
    if r is None:
      c = place.members[-1][1]
      r = {"side": place.side, "la": c["la"], "lo": c["lo"], "h": c["h"], "on": False, "off": "", "right": 0, "starts": 0, "done": 0}
      self.list.append(r)
    return r

  def score(self, place, right):
    """A start that was only written down was right, or not: then the place has to earn it again. How many in a row now."""
    r = self._record(place)
    r["right"] = r.get("right", 0) + 1 if right else 0
    if not right:
      r["on"] = False
    self.save()
    return r["right"]

  def earned(self, place):
    """Switches the place on if it has been right often enough. True: it was not on before."""
    r = self.find(place)
    return r is not None and not r.get("on") and r.get("off") != OWNER and r.get("right", 0) >= RIGHT_NEEDED and place.ready and self.approve(place)

  def approve(self, place):
    """False: it was switched off, and the driver has not changed lanes there twice since."""
    r = self._record(place)
    if r.get("off") not in (None, "", OWNER) and place.counts[MOVED] < r.get("moves", 0) + 2:
      return False
    r.update(on=True, off="", moves=place.counts[MOVED])
    self.save()
    return True

  def owner_off(self, place):
    self.switch_off(self._record(place), OWNER, place.counts[MOVED])

  def switch_off(self, r, why, moves):
    r.update(on=False, off=why, moves=moves, right=0)
    self.save()

  def save(self):
    if self.path:
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      tmp = self.path + ".tmp"
      with open(tmp, "w") as f:
        json.dump(self.list, f)
      os.replace(tmp, self.path)


class LaneMemory:
  """Fed one sample per model frame (read_sample)."""

  def __init__(self, visits_path=VISITS_PATH, places_path=None, log=None, mode=LOG):
    self.memory = Memory(visits_path)
    self.approvals = Approvals(places_path)
    self.log = log if log is not None else (lambda line: None)
    self.mode = mode
    self.sides = {LEFT: SideState("left"), RIGHT: SideState("right")}
    self.go, self.go_t = 0, -1e9
    self.ahead = 0
    self.d = 0.          # odometer [m]
    self.th = 0.         # heading by the wheels [rad], + right
    self.t = None
    self.last_corner = -1e9
    self.trial = None
    self._drop()

  def _drop(self):
    """Forget the road behind: at the start, after a gap and after a turn."""
    self.points = deque(maxlen=int((APPROACH_M + 200.) / STEP_M))
    self.lanes = deque()       # (d, middle of our lane, a lane seen on the left, on the right), every 0.2 m
    self.recent = deque(maxlen=JUMP_FRAMES + 1)
    self.fix = None            # (t, la, lo) of the last good one
    self.heading = math.nan
    self.changes = {LEFT: [], RIGHT: []}
    self.lane_change = None
    self.jump_hold = {LEFT: 0, RIGHT: 0}
    self.blinker_s = {LEFT: 0., RIGHT: 0.}
    self.point = {LEFT: [False, False], RIGHT: [False, False]}     # since the last point: the blinker, a lane seen
    self.lane_n = {LEFT: 0, RIGHT: 0}
    self.lane_d = {LEFT: -1e9, RIGHT: -1e9}
    self.crossed_t = -1e9
    self.pending = None        # (side, odometer at the navigation's point)
    self.starts = {LEFT: [], RIGHT: []}
    self.scored = {LEFT: [], RIGHT: []}    # for each of them: does it count for or against its place
    self.watch = {LEFT: None, RIGHT: None}
    self.noticed = {LEFT: None, RIGHT: None}
    self.notice_t = {LEFT: (None, -1e9), RIGHT: (None, -1e9)}      # (since when, when last)

  def stop(self):
    self.go, self.ahead, self.trial = 0, 0, None

  @property
  def moving(self):
    """A lane change it started is under way (from laneChangeStarting to the end of laneChangeFinishing)."""
    return self.trial is not None and self.trial["state"] in (2, 3)

  # *** one frame ***

  def update(self, s):
    dt = 0. if self.t is None else s.t - self.t
    if dt < 0. or dt > GAP_S:
      self._drop()
      self.stop()
      dt = 0.
    self.t = s.t
    self.d += max(s.v, 0.) * dt
    self.th += s.curvature * s.v * dt
    la, lo, h = self._place_now(s)

    blinker = {LEFT: s.left and not s.right, RIGHT: s.right and not s.left}
    for side in SIDES:
      self.blinker_s[side] = self.blinker_s[side] + dt if blinker[side] else 0.
    self._lane_beside(s)
    for side in SIDES:
      self.point[side][0] |= blinker[side]
      self.point[side][1] |= self.lane_n[side] >= LANE_FRAMES
    if not self.points or self.d - self.points[-1][0] >= STEP_M:
      self.points.append((self.d, la, lo, h, self.th, *self.point[LEFT], *self.point[RIGHT]))
      self.point = {LEFT: [False, False], RIGHT: [False, False]}
    self._changes(s, la, lo, h, blinker)
    if self.go and (s.t - self.go_t > GO_S or s.lane_change in (2, 3) or not blinker[LEFT if self.go == GO[LEFT] else RIGHT]):
      self.go = 0
    for side in SIDES:
      self._decide(s, side, la, lo, h)
    self.ahead = next((GO[side] for side in SIDES if self._notice(s, side, la, lo, h)), 0)
    self._follow(s)
    self._turn(s)

  def _place_now(self, s):
    """Where the car is now, from the last fix moved on by its age. NaN without a good one."""
    g = s.gps
    if g is not None and g.ok and g.error < GPS_MAX_ERROR_M and (self.fix is None or g.t > self.fix[0]):
      self.fix = g.t, g.la, g.lo
      if g.speed >= HEADING_SPEED_MIN:
        self.heading = _wrap(g.bearing)
    if self.fix is None or s.t - self.fix[0] > GPS_MAX_AGE_S or math.isnan(self.heading):
      return math.nan, math.nan, math.nan
    t, la, lo = self.fix
    ahead, r = s.v * (GPS_DELAY_S + max(s.t - t, 0.)), math.radians(self.heading)
    return la + ahead * math.cos(r) / M_PER_DEG, lo + ahead * math.sin(r) / (M_PER_DEG * math.cos(math.radians(la))), self.heading

  def _lane_beside(self, s):
    left, right = self.sides[LEFT], self.sides[RIGHT]
    left.update_lane_geometry(s.lines[0], s.probs[0], s.lines[1], s.edges[0], cur_prob=s.probs[1])
    right.update_lane_geometry(s.lines[3], s.probs[3], s.lines[2], s.edges[1], cur_prob=s.probs[2])
    left.update_obstacles(s.left_bsm, False)
    right.update_obstacles(s.right_bsm, False)
    # On the left a road that goes on may be the oncoming lane: there only a lane or an edge a lane away counts (room).
    seen = {LEFT: left.room, RIGHT: right.room or (right.dist_to_edge > EDGE_M and right.dist_to_edge_far > EDGE_M)}
    for side in SIDES:
      self.lane_n[side] = self.lane_n[side] + 1 if seen[side] else 0
      if self.lane_n[side] >= LANE_FRAMES and s.t - self.crossed_t > CROSSED_S:
        self.lane_d[side] = self.d

  def _changes(self, s, la, lo, h, blinker):
    """The lane changes that were made, by the car or by hand, toward a blinker that was on."""
    mid = (float(s.lines[1].y[0]) + float(s.lines[2].y[0])) / 2.
    if not self.lanes or self.d - self.lanes[-1][0] >= .2:
      self.lanes.append((self.d, mid, self.lane_n[LEFT] >= LANE_FRAMES, self.lane_n[RIGHT] >= LANE_FRAMES))
      while self.d - self.lanes[0][0] > APPROACH_M + 120.:
        self.lanes.popleft()
    self.recent.append((mid, s.probs[1] + s.probs[2], s.v, self.d, la, lo, h, blinker[LEFT], blinker[RIGHT]))
    if s.lane_change == 2 and self.lane_change is None:            # laneChangeStarting
      side = LEFT if blinker[LEFT] else RIGHT if blinker[RIGHT] else None
      self.lane_change = (side, self.d, la, lo, h)
    elif s.lane_change != 2 and self.lane_change is not None:
      side, *where = self.lane_change
      if s.lane_change == 3 and side is not None:                  # laneChangeFinishing: it went through
        self._note(side, where, "car")
      self.lane_change = None
    for side in SIDES:
      self.jump_hold[side] -= 1
      if len(self.recent) == self.recent.maxlen:
        old, middle = self.recent[0], self.recent[len(self.recent) // 2]
        if (mid - old[0]) * SIGN[side] > LANE_JUMP_M and old[2] > 3. and old[1] > .4:
          if self.jump_hold[side] <= 0:
            self.crossed_t = s.t
            self.lane_d = {LEFT: -1e9, RIGHT: -1e9}                # another lane now: what was seen beside the old one is gone
            if any(q[7 if side == LEFT else 8] for q in self.recent):
              self._note(side, middle[3:7], "hand")
          self.jump_hold[side] = JUMP_AGAIN_FRAMES

  def _note(self, side, where, by):
    d, la, lo, h = where
    self.changes[side] = [c for c in self.changes[side] if self.d - c["d"] < APPROACH_M + 200.] + [{"d": d, "la": la, "lo": lo, "h": h, "by": by}]

  def _crossed(self, side, d, end):
    """(how far the middle of the lane swung, whether that change really crossed a line). The car's lane change also ends well where the
    lane only widens and splits: 18 of the 60 of 2026-12-16..28."""
    q = np.array([x for x in self.lanes if d - 25. < x[0] < min(d + 75., end)], float).reshape(-1, 4)
    m = q[q[:, 0] > d - 5., 1] * SIGN[side]
    if len(m) < 10:
      return 0., False
    swing = float(m[int(np.argmin(m)):].max() - m.min())
    lane = q[:, 2 if side == LEFT else 3]
    before, after = lane[q[:, 0] <= d + 40.], lane[(q[:, 0] > d + 45.) & (q[:, 0] < d + 70.)]
    gone = side == RIGHT and before.any() and len(after) > 0 and after.mean() < .1
    return swing, swing >= SWING_M or (swing >= SWING_GONE_M and bool(gone))

  # *** the start ***

  def conditions(self, s, side):
    """Everything but the place, by name. The car's own limits (speed, distance, blind spot) are the ones of equinox_desire.py."""
    return {
      "blinker": self.blinker_s[side] >= BLINKER_S,
      "speed": s.v >= SPEED_MIN,
      "dist": TURN_DIST_MIN < s.dist <= TURN_DIST_MAX,
      "bsm": self.sides[side].bsd_hold_counter <= 0,
      "steer": bool(s.lat_active),
      "hands": not (s.pressed and s.torque * SIGN[side] > 0.),      # no push the other way (torque > 0 is to the left)
      "lane": self.d - self.lane_d[side] <= LANE_HOLD_M,
    }

  def _decide(self, s, side, la, lo, h):
    if math.isnan(la) or not s.atc_type.startswith((f"atc {side}", f"turn {side}")) or "cancel" in s.atc_type:
      return self._leave(s, side)
    place = self.memory.here(side, la, lo, h, s.dist)
    if place is None:
      return self._leave(s, side)
    if self.blinker_s[side] <= 0. or any(p is place and self.d - d < AGAIN_M for d, p in self.starts[side]):
      return None
    on = self.conditions(s, side)
    if self.watch[side] is None:
      self.watch[side] = {"n": 0, **dict.fromkeys(on, 0)}
    w = self.watch[side]
    w["n"] += 1
    for k, ok in on.items():
      w[k] += ok
    if not all(on.values()):
      return None
    self.watch[side] = None
    approval = self.approvals.find(place)
    approved = bool(approval is not None and approval.get("on"))
    sent = self.mode == ON and approved and s.lane_change not in (2, 3)      # the driver's own push was first: nothing to add
    self.starts[side].append((self.d, place))
    # a start that was sent answers for itself (_follow); where the driver was faster than a place that is on, there is nothing to learn
    self.scored[side].append(not sent and not (approved and self.mode == ON))
    if sent:
      self.go, self.go_t = GO[side], s.t
      self.trial = {"side": side, "place": place, "approval": approval, "t": s.t, "d": self.d, "state": 0}
      approval["starts"] = approval.get("starts", 0) + 1
    self._write(s, "start", side=side, sent=sent, approved=approved, moved=place.counts[MOVED], stayed=place.counts[STAYED], dist=round(s.dist),
                kph=round(s.v * 3.6), changing=int(s.lane_change), pressed=bool(s.pressed))
    return None

  def _notice(self, s, side, la, lo, h):
    """laneMemoryAhead: a place that would start with the blinker is NOTICE_S ahead, or here and not started yet. For the driver's
    notice (equinox_atc.py) and the label while the blinker waits; it starts nothing."""
    if self.go == GO[side]:
      return True
    last = self.noticed[side]
    if (not s.atc_type.startswith((f"atc {side}", f"turn {side}")) or "cancel" in s.atc_type or s.lane_change in (2, 3) or
        not TURN_DIST_MIN < s.dist <= TURN_DIST_MAX or
        (last is not None and any(d >= last[0] and p is last[1] for d, p in self.starts[side])) or       # it has started
        (last is not None and any(last[0] < c["d"] and self.d - c["d"] < AGAIN_M for c in self.changes[side]))):     # or the driver has moved over
      self.notice_t[side] = (None, -1e9)
      return False
    place = None
    if not math.isnan(la) and s.v >= SPEED_MIN and s.lat_active:
      place = self.memory.here(side, la, lo, h, s.dist, BEFORE_M + NOTICE_S * s.v, NOTICE_LOOK_M)
    if place is not None and (any(p is place and self.d - d < AGAIN_M for d, p in self.starts[side]) or
                              (place.often_there and self.d - self.lane_d[side] > NOTICE_LANE_M)):
      place = None
    since, seen = self.notice_t[side]
    if place is None:
      if s.t - seen > NOTICE_OFF_S:
        since = None
      self.notice_t[side] = (since, seen)
      return since is not None and seen - since >= NOTICE_ON_S and self._to_show(side)
    since = s.t if since is None else since
    self.notice_t[side] = (since, s.t)
    if s.t - since < NOTICE_ON_S:
      return False
    if last is None or last[1] is not place or self.d - last[0] > AGAIN_M:
      self.noticed[side] = self.d, place
      self._write(s, "notice", side=side, sent=self._to_show(side), dist=round(s.dist), kph=round(s.v * 3.6))
    return self._to_show(side)

  def _to_show(self, side):
    """The place of the last notice may start: the setting is On and so is the place."""
    approval = self.approvals.find(self.noticed[side][1]) if self.noticed[side] is not None else None
    return self.mode == ON and approval is not None and bool(approval.get("on"))

  def _leave(self, s, side):
    """A ready place went by with the blinker on: which condition was never (or how seldom) met."""
    w, self.watch[side] = self.watch[side], None
    if w is not None:
      n = w.pop("n")
      self._write(s, "pass", side=side, frames=n, met={k: round(c / n, 2) for k, c in w.items() if c < n})

  # *** what came of a start that was sent: the place is switched off at the first sign that it was not wanted ***

  def _follow(self, s):
    q = self.trial
    if q is None:
      return
    # states: 0 sent, 2 starting, 3 finishing, 4 done, until the turn shows whether a line was crossed. A push the other way counts until
    # the car is across: 32 of the driver's 139 finished changes of 2026-11..12 ended with one, to straighten the car.
    if s.pressed and s.torque * SIGN[q["side"]] > 0. and q["state"] in (0, 2):     # torque > 0 is to the left
      self._off(s, "pushed back")
    elif q["state"] == 0:
      if s.lane_change == 2:
        q["state"] = 2
      elif s.t - q["t"] > GO_S + 1.:                                         # something of equinox_desire's own held it
        self._write(s, "not_started", side=q["side"])
        self.trial = None
    elif q["state"] == 3 and s.lane_change != 3:
      q["state"] = 4
    elif q["state"] == 2 and s.lane_change != 2:
      if s.lane_change == 3:
        q["state"] = 3
      elif self.sides[q["side"]].bsd_hold_counter > 0:                       # a car came up beside it: no fault of the place
        self._write(s, "not_started", side=q["side"], why="bsm")
        self.trial = None
      else:
        self._off(s, "cut short")

  def _off(self, s, why):
    q, self.trial = self.trial, None
    self.go = 0
    self.approvals.switch_off(q["approval"], why, q["place"].counts[MOVED])
    self._write(s, "off", side=q["side"], why=why)

  # *** the turn itself, and what it teaches ***

  def _turn(self, s):
    if s.info in (1, 2) and s.dist <= POINT_M:
      self.pending = (LEFT if s.info == 1 else RIGHT, self.d + s.dist)
    if self.pending is None:
      return
    side, point = self.pending
    if self.d > point + TURN_WITHIN_M:
      self.pending = None
      if self.starts[side]:
        self._write(s, "no_turn", side=side, starts=len(self.starts[side]), changed=len(self.changes[side]))
        if not self.changes[side]:       # the driver neither turned nor changed lanes: it would have been wrong
          for (_, place), counts in zip(self.starts[side], self.scored[side], strict=True):
            if counts:
              self.approvals.score(place, False)
      self.starts[side], self.scored[side] = [], []
      return
    # the heading over the last stretch of road
    first = next((p for p in self.points if self.d - p[0] <= TURN_WITHIN_M and p[0] > self.last_corner), None)
    if first is None:
      return
    turned = (self.th - first[4]) * SIGN[side]
    if math.degrees(turned) < TURN_DEG:
      return
    corner = next((p[0] for p in self.points if p[0] >= first[0] and (p[4] - first[4]) * SIGN[side] >= turned / 2.), self.d)
    try:
      self._learn(s, side, corner)
    finally:
      self.last_corner = self.d
      keep = self.t, self.fix, self.heading, self.recent
      self._drop()
      self.t, self.fix, self.heading, self.recent = keep

  def _learn(self, s, side, corner):
    self._leave(s, side)
    start, end = max(corner - APPROACH_M, self.last_corner + AFTER_TURN_M), corner - CORNER_CLEAR_M
    col = 5 if side == LEFT else 7
    points = [(p[0] - corner, *p[1:5], p[col], p[col + 1]) for p in self.points if start <= p[0] <= end]
    changes = [c for c in self.changes[side] if start <= c["d"] <= end]
    cars = [c["d"] for c in changes if c["by"] == "car"]
    changes = [c for c in changes if c["by"] == "car" or not any(-15. < c["d"] - k < 90. for k in cars)]
    if len(points) < 4:
      return
    kept = []
    for c in changes:
      swing, real = self._crossed(side, c["d"], end)
      kept.append({"s": round(c["d"] - corner, 1), "la": round(c["la"], 7), "lo": round(c["lo"], 7), "h": round(c["h"], 1), "by": c["by"],
                   "swing": round(swing, 1), "real": real})
    visit = Visit(side, points, [c for c in kept if not math.isnan(c["la"])], s.when)

    made = [c["s"] for c in kept if c["real"]]
    results = []
    for (d, place), counts in zip(self.starts[side], self.scored[side], strict=True):
      at = d - corner
      is_ = ("right" if any(at - MATCH_BEFORE_M <= k <= at + MATCH_AFTER_M for k in made) else
             "early" if any(k > at for k in made) else "late" if made else "wrong")
      results.append({"at": round(-at), "is": is_})
      if counts:
        results[-1]["row"] = self.approvals.score(place, is_ == "right")
      if self.trial is not None and self.trial["place"] is place:
        if is_ == "right":
          self.trial["approval"]["done"] = self.trial["approval"].get("done", 0) + 1
          self.approvals.save()
          self.trial = None
        else:
          self._off(s, "no line crossed")
    blinker = [-p[0] for p in points if p[5]]
    early = bool(blinker) and max(blinker) > EARLY_BLINKER_M
    if early or results or changes:
      self._write(s, "turn", side=side, starts=results, changed=[[round(-c["s"]), c["by"], c["real"]] for c in kept],
                  blinker=round(max(blinker)) if blinker else 0, visits=len(self.memory.visits))
    if early:
      before = sum(len(n.places) for n in self.memory.near.values())
      self.memory.add(visit)
      if sum(len(n.places) for n in self.memory.near.values()) > before:
        self._write(s, "ready", side=side)
    # after this visit has been learned: a place that was switched off counts the changes made there since
    for place in [p for n in self.memory.near.values() for p in n.places if p.side == side] if results else []:
      if self.approvals.earned(place):
        self._write(s, "approved", side=side, moved=place.counts[MOVED])

  def _write(self, s, event, **kw):
    self.log(json.dumps({"t": round(s.t, 2), "when": s.when, "event": event, **kw}, separators=(",", ":")))


class Gps(SimpleNamespace):
  """t: when it came (boot time), la, lo, error: horizontal accuracy [m], ok: has a fix, speed [m/s], bearing [deg]"""


def read_sample(sm, now, gps_service, wall):
  """What LaneMemory reads, from the messages. None: the model's message is not whole."""
  m, cs, navi, g = sm["modelV2"], sm["carState"], sm["equinoxNavi"], sm[gps_service]
  if len(m.laneLines) != 4 or len(m.laneLineProbs) != 4 or len(m.roadEdges) != 2 or len(m.laneLines[0].y) != 33:
    return None
  fresh = now - sm.recv_time["equinoxNavi"] < .5
  gps = Gps(t=sm.recv_time[gps_service], la=float(g.latitude), lo=float(g.longitude), error=float(g.horizontalAccuracy), ok=bool(g.hasFix),
            speed=float(g.speed), bearing=float(g.bearingDeg)) \
    if sm.recv_time[gps_service] > 0. else None
  return SimpleNamespace(
    t=now, when=int(wall), v=float(cs.vEgo), curvature=float(sm["controlsState"].curvature), left=bool(cs.leftBlinker), right=bool(cs.rightBlinker),
    left_bsm=bool(cs.leftBlindspot), right_bsm=bool(cs.rightBlindspot), pressed=bool(cs.steeringPressed), torque=float(cs.steeringTorque),
    lat_active=bool(sm["carControl"].latActive), lane_change=int(m.meta.laneChangeState.raw), lines=list(m.laneLines),
    probs=[float(p) for p in m.laneLineProbs], edges=list(m.roadEdges),
    atc_type=str(navi.atcType) if fresh else "", info=int(navi.xTurnInfo) if fresh else 0, dist=float(navi.xDistToTurn) if fresh else 0., gps=gps)


# *** on the car: a thread of equinox_nda ***

ERRORS_MAX = 5
MODE_EVERY_S = 2.
NOTHING = (0, False, 0, -1e9)
_state = NOTHING           # (side to start to, a change it started is under way, side of a place ahead, when this was so): from the thread to equinox_nda's loop


def state(now):
  """equinoxNavi.laneMemoryGo, laneMemoryMoving, laneMemoryAhead. Nothing once the thread is late or gone."""
  *what, t = _state
  return tuple(what) if 0. <= now - t < .3 else NOTHING[:-1]


def read_mode(params):
  try:
    v = params.get("EquinoxLaneMemory")
    v = LOG if v is None or str(v) == "" else int(v)
    return v if v in (OFF, LOG, ON) else LOG
  except Exception:        # a key this build does not know, or no number
    return LOG


def append_log(line, path=LOG_PATH):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  if os.path.exists(path) and os.path.getsize(path) > LOG_MAX_BYTES:
    os.replace(path, path + ".1")
  with open(path, "a") as f:
    f.write(line + "\n")


def record(sm, gps_service, lane, params=None, frames=None):
  """Feeds the messages to `lane` until it has failed ERRORS_MAX times. frames: stop after so many updates (tests)."""
  global _state
  errors, mode_t = 0, -1e9
  while errors < ERRORS_MAX and (frames is None or frames > 0):
    frames = None if frames is None else frames - 1
    try:
      sm.update(1000)
      now = time.monotonic()
      if params is not None and now - mode_t > MODE_EVERY_S:
        mode_t, lane.mode = now, read_mode(params)
      if lane.mode == OFF:
        _state = NOTHING
        lane.stop()
      elif sm.updated["modelV2"]:
        s = read_sample(sm, now, gps_service, time.time())
        if s is not None:
          lane.update(s)
          _state = (lane.go, lane.moving, lane.ahead, now)
    except Exception as e:
      errors += 1
      _state = NOTHING
      lane.stop()
      print(f"equinox_lane_memory: {type(e).__name__}: {e}" + (", stopped" if errors >= ERRORS_MAX else ""))
      time.sleep(.1)
  _state = NOTHING
  return errors


def recorder():
  """The thread. Whatever goes wrong ends the memory and nothing else."""
  try:
    import cereal.messaging as messaging
    from openpilot.common.gps import get_gps_location_service
    from openpilot.common.params import Params

    params = Params()
    gps_service = get_gps_location_service(params)
    lane = LaneMemory(places_path=PLACES_PATH, log=append_log)
    lane.memory.load()
    lane.approvals.load()
    record(messaging.SubMaster(["modelV2", "carState", "carControl", "controlsState", "equinoxNavi", gps_service], poll="modelV2"), gps_service, lane, params)
  except Exception as e:
    print(f"equinox_lane_memory: off: {type(e).__name__}: {e}")
