#!/usr/bin/env python3
"""Equinox custom: remembers where the driver changed lanes before a navigation turn. RECORD ONLY.

docs/equinox/lane_memory_design.md. Nothing in driving reads this: it publishes no message and has no
output but two files under /data/log/equinox:

  lane_memory_visits.jsonl   the approaches it learned from (they hold places the driver goes to: they stay on the device)
  lane_memory.jsonl          what it would have done: "would" (it would have started the lane change here, with the blinker
                             alone), "pass" (a remembered place went by with the blinker on, and why it would not) and
                             "turn" (the turn was made: was each "would" right, and what was changed without one)

It runs as a thread of equinox_nda, not as a process of its own: openpilot refuses to engage while a managed process that
should run does not (processNotRunning), and a recorder must not be able to do that.
"""
import json
import math
import os
import time
from collections import deque
from types import SimpleNamespace

import numpy as np

from openpilot.frogpilot.controls.lib.equinox_desire import SideState

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
VISITS_PATH = os.path.join(LOG_DIR, "lane_memory_visits.jsonl")
LOG_PATH = os.path.join(LOG_DIR, "lane_memory.jsonl")
LOG_MAX_BYTES = 1024 * 1024
VISITS_MAX = 400          # approaches kept; the oldest go first
NEWEST = 40               # and only so many, the newest, are looked at for one place: 400 on one road took 0.3 s a frame on the comma 3
VERSION = 1

LEFT, RIGHT = "left", "right"
SIDES = (LEFT, RIGHT)
SIGN = {LEFT: -1., RIGHT: 1.}      # curvature > 0 and y > 0 are to the right

# *** the rule: the design's section 4 ***
ZONE_BEFORE_M, ZONE_AFTER_M = 40., 25.     # a place counts from this far before it to this far after it
ZONE_SIDE_M, ZONE_HEADING_DEG = 15., 30.
SHARE_MIN = .5                             # of the visits with the blinker on there, so many changed lanes
NEED = {LEFT: 2, RIGHT: 1}                 # visits that changed lanes there
BLINKER_S = .5
SPEED_MIN = 15 / 3.6
TURN_DIST_MIN, TURN_DIST_MAX = 100., 500.  # [m] to the navigation's point
RIGHT_EDGE_M = 3.                          # right: the road goes on this far beyond our line, 1 s and 2 s ahead
LEFT_CLOSE_M, LEFT_OPEN_M = 2., 2.5        # left: the edge was closer than this, and now a lane opens
LEFT_CLOSE_S = 6.
EDGE_FRAMES, CLOSE_FRAMES = 4, 6
SAME_PATH_M = 1.5                          # two visits took the same way, sideways, around a place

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
NEAR_M = 700.              # places this near are looked at
M_PER_DEG = 111320.


def _wrap(deg):
  return (deg + 180.) % 360. - 180.


def _relative(la, lo, h, place):
  """The place as seen from (la, lo) with heading h [deg]: metres ahead, metres aside, degrees between the headings."""
  y = (place["la"] - la) * M_PER_DEG
  x = (place["lo"] - lo) * M_PER_DEG * np.cos(np.radians(place["la"]))
  r = np.radians(h)
  return x * np.sin(r) + y * np.cos(r), np.abs(x * np.cos(r) - y * np.sin(r)), np.abs(_wrap(h - place["h"]))


def _in_zone(rel, before=ZONE_BEFORE_M, after=ZONE_AFTER_M):
  ahead, aside, turn = rel
  return (ahead < before) & (ahead > -after) & (aside < ZONE_SIDE_M) & (turn < ZONE_HEADING_DEG)


class Visit:
  """One approach to a turn the car made: a point every STEP_M and the lane changes toward the turn."""
  KEYS = ("s", "la", "lo", "h", "th", "bl", "near")

  def __init__(self, side, points, changes, when=0):
    self.side, self.when = side, when
    # s: metres before the corner (negative), la/lo NaN without a fix, h: heading [deg], th: heading by the wheels [rad],
    # bl: the blinker was on, near: the left edge was close within the last LEFT_CLOSE_S
    p = np.array(points, float).reshape(-1, len(self.KEYS))
    for i, k in enumerate(self.KEYS):
      setattr(self, k, p[:, i])
    self.changes = changes     # [{"s", "la", "lo", "h", "by"}]
    known = np.flatnonzero(~np.isnan(self.la))
    self.box = [float(q) for k in (self.la[known], self.lo[known]) for q in (k.min(), k.max())] if len(known) else None

  def passes_by(self, place):
    """A quick no for the roads elsewhere."""
    margin = 60. / M_PER_DEG
    return self.box is not None and self.box[0] - margin < place["la"] < self.box[1] + margin and self.box[2] - margin < place["lo"] < self.box[3] + margin

  def at(self, place):
    """Where on this approach the place lies [m, as s], or None."""
    ahead, aside, turn = _relative(self.la, self.lo, self.h, place)
    ok = (np.abs(ahead) < STEP_M) & (aside < ZONE_SIDE_M) & (turn < ZONE_HEADING_DEG)
    if not ok.any():
      return None
    k = int(np.argmin(np.where(ok, np.abs(ahead), np.inf)))
    return float(self.s[k] + ahead[k])

  def blinker_in(self, place):
    return bool((_in_zone(_relative(self.la, self.lo, self.h, place)) & (self.bl > 0)).any())

  def changed_in(self, place):
    return any(bool(_in_zone(_relative(c["la"], c["lo"], c["h"], place), ZONE_BEFORE_M + 20., ZONE_AFTER_M + 20.)) for c in self.changes)

  def near_at(self, s):
    k = np.flatnonzero(np.abs(self.s - s) <= STEP_M)
    return bool(len(k) and (self.near[k] > 0).any())

  def dump(self):
    points = [[round(float(a), 1), None if math.isnan(b) else round(float(b), 7), None if math.isnan(c) else round(float(c), 7),
               None if math.isnan(d) else round(float(d), 1), round(float(e), 4), int(f), int(g)]
              for a, b, c, d, e, f, g in zip(*(getattr(self, k) for k in self.KEYS), strict=True)]
    return json.dumps({"v": VERSION, "side": self.side, "when": self.when, "points": points, "changes": self.changes}, separators=(",", ":"))

  @staticmethod
  def load(line):
    q = json.loads(line)
    if q["v"] != VERSION or q["side"] not in SIDES:
      raise ValueError("not a visit of this version")
    points = [[math.nan if x is None else float(x) for x in p] for p in q["points"]]
    changes = [{**{k: float(c[k]) for k in ("s", "la", "lo", "h")}, "by": str(c["by"])} for c in q["changes"]]
    if not points or any(len(p) != len(Visit.KEYS) for p in points):
      raise ValueError("points")
    return Visit(q["side"], points, changes, q["when"])


def path_apart(a, sa, b, sb):
  """How far apart, sideways [m], the two visits' ways grow around one place (at sa on a, sb on b). None: too little of them is known."""
  grid = np.arange(-PATH_BEFORE_M, PATH_AFTER_M + 1., STEP_M)
  xa, xb = sa + grid, sb + grid
  ok = (xa >= a.s[0]) & (xa <= a.s[-1]) & (xb >= b.s[0]) & (xb <= b.s[-1])
  if ok[:int(PATH_BEFORE_M / STEP_M)].sum() < 8 or ok.sum() < 14:
    return None
  d = (np.interp(xa, a.s, a.th) - np.interp(xb, b.s, b.th))[ok]
  return float(np.max(np.abs(np.cumsum(d - np.median(d[:7])) * STEP_M)))


class Memory:
  """The visits, and what they say about a place."""

  def __init__(self, path=VISITS_PATH):
    self.path = path
    self.visits = []
    self.cache = {}

  def load(self):
    lines = []
    try:
      with open(self.path, encoding="utf8", errors="replace") as f:
        text = f.read()
    except FileNotFoundError:
      return
    if text and not text.endswith("\n"):               # the power went off while a line was written: the next one starts its own
      with open(self.path, "a") as f:
        f.write("\n")
    lines = text.splitlines()
    for line in lines:
      try:
        self.visits.append(Visit.load(line))
      except (ValueError, KeyError, TypeError):      # a line cut short by the power going off
        continue
    self.visits = self.visits[-VISITS_MAX:]
    if len(lines) > VISITS_MAX * 5 // 4:
      tmp = self.path + ".tmp"
      with open(tmp, "w") as f:
        f.write("".join(v.dump() + "\n" for v in self.visits))
      os.replace(tmp, self.path)

  def add(self, visit):
    self.visits = (self.visits + [visit])[-VISITS_MAX:]
    self.cache = {}
    if self.path:
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      with open(self.path, "a") as f:
        f.write(visit.dump() + "\n")

  def near(self, side, la, lo):
    """Every remembered change toward this side within NEAR_M: [(visit, change)]"""
    k = M_PER_DEG * math.cos(math.radians(la))
    return [(v, c) for v in self.visits if v.side == side for c in v.changes
            if math.hypot((c["la"] - la) * M_PER_DEG, (c["lo"] - lo) * k) < NEAR_M][-NEWEST:]

  def judge(self, visit, change):
    """(visits that changed lanes there, visits that had the blinker on and did not), or None: a place not to be used."""
    key = (id(visit), change["s"])
    if key not in self.cache:
      self.cache[key] = self._judge(visit, change)
    return self.cache[key]

  def _judge(self, visit, change):
    if visit.side == LEFT and not visit.near_at(change["s"]):
      return None                    # there was a lane on the left all along: it may be the oncoming one next time
    if visit.side == LEFT:           # the camera misses the way into a lane that just opens, so the way the car took is compared
      ways = self._ways(visit, change)
      yes = sum(apart <= SAME_PATH_M for _, _, apart in ways)
      return yes, len(ways) - yes
    yes = no = 0
    for v in self._passing(visit, change):
      if v.blinker_in(change):
        yes, no = (yes + 1, no) if v.changed_in(change) else (yes, no + 1)
    return yes, no

  def _passing(self, visit, change):
    return [v for v in self.visits if v.side == visit.side and v.passes_by(change)][-NEWEST:]

  def _ways(self, visit, change):
    """[(a visit with the blinker on there, where on it the place lies, how far apart its way is from the way of `visit`)]"""
    out = []
    for v in self._passing(visit, change):
      s = v.at(change)
      if s is None or not (v.bl[np.abs(v.s - s) <= ZONE_AFTER_M] > 0).any():
        continue
      apart = 0. if v is visit else path_apart(v, s, visit, change["s"])
      if apart is not None:
        out.append((v, s, apart))
    return out

  def apart_from(self, new, visit, change):
    """How far the way of a new visit is from the ways that went into this lane before: the middle one of all of them [m], or None.
    Against the one visit that made the place alone, a turn into the same lane was called wrong: 1.6 m from that one and
    0.6..1.3 m from the seven others (0000005d, 657 s)."""
    here = new.at(change)
    if here is None:
      return None
    q = [path_apart(new, here, v, s) for v, s, apart in self._ways(visit, change) if apart <= SAME_PATH_M]
    q = [x for x in q if x is not None]
    return float(np.median(q)) if q else None

  def judged(self, visit, change):
    return (id(visit), change["s"]) in self.cache

  def known(self, visit, change):
    q = self.judge(visit, change)
    return q is not None and q[0] >= NEED[visit.side] and q[0] / (q[0] + q[1]) >= SHARE_MIN


class LaneMemory:
  """Fed one sample per model frame (read_sample)."""

  def __init__(self, visits_path=VISITS_PATH, log=None):
    self.memory = Memory(visits_path)
    self.log = log if log is not None else (lambda line: None)
    self.sides = {LEFT: SideState("left"), RIGHT: SideState("right")}
    self.d = 0.          # odometer [m]
    self.th = 0.         # heading by the wheels [rad], + right
    self.t = None
    self.last_corner = -1e9
    self._drop()

  def _drop(self):
    """Forget the road behind: at the start, after a gap and after a turn."""
    self.points = deque(maxlen=int((APPROACH_M + 200.) / STEP_M))
    self.recent = deque(maxlen=JUMP_FRAMES + 1)
    self.fix = None            # (t, la, lo) of the last good one
    self.heading = math.nan
    self.changes = {LEFT: [], RIGHT: []}
    self.lane_change = None
    self.jump_hold = {LEFT: 0, RIGHT: 0}
    self.blinker_s = {LEFT: 0., RIGHT: 0.}
    self.point_bl = {LEFT: False, RIGHT: False}
    self.edge_n = {LEFT: 0, RIGHT: 0}
    self.close_n, self.close_t, self.near_t = 0, -1e9, -1e9
    self.pending = None        # (side, odometer at the navigation's point)
    self.woulds = {LEFT: [], RIGHT: []}
    self.said = {LEFT: False, RIGHT: False}
    self.watch = {LEFT: None, RIGHT: None}
    self.places, self.places_at, self.places_side = [], -1e9, None
    self.where, self.unjudged = {}, []

  # *** one frame ***

  def update(self, s):
    dt = 0. if self.t is None else s.t - self.t
    if dt < 0. or dt > GAP_S:
      self._drop()
      dt = 0.
    self.t = s.t
    self.d += max(s.v, 0.) * dt
    self.th += s.curvature * s.v * dt
    la, lo, h = self._place_now(s)

    blinker = {LEFT: s.left and not s.right, RIGHT: s.right and not s.left}
    for side in SIDES:
      self.blinker_s[side] = self.blinker_s[side] + dt if blinker[side] else 0.
      self.point_bl[side] |= blinker[side]
      if not blinker[side]:
        self.said[side] = False
    self._edges(s)
    if not self.points or self.d - self.points[-1][0] >= STEP_M:
      self.points.append((self.d, la, lo, h, self.th, self.point_bl[LEFT], self.point_bl[RIGHT], s.t - self.near_t <= LEFT_CLOSE_S))
      self.point_bl = dict(blinker)
    self._changes(s, la, lo, h, blinker)
    for side in SIDES:
      self._decide(s, side, la, lo, h)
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

  def _edges(self, s):
    left, right = self.sides[LEFT], self.sides[RIGHT]
    left.update_lane_geometry(s.lines[0], s.probs[0], s.lines[1], s.edges[0], cur_prob=s.probs[1])
    right.update_lane_geometry(s.lines[3], s.probs[3], s.lines[2], s.edges[1], cur_prob=s.probs[2])
    left.update_obstacles(s.left_bsm, False)
    right.update_obstacles(s.right_bsm, False)
    limit = {LEFT: LEFT_OPEN_M, RIGHT: RIGHT_EDGE_M}
    for side, q in self.sides.items():
      open_now = q.dist_to_edge > limit[side] and (side == LEFT or q.dist_to_edge_far > limit[side])
      self.edge_n[side] = self.edge_n[side] + 1 if open_now else 0
    close = left.dist_to_edge < LEFT_CLOSE_M
    self.close_n = self.close_n + 1 if close else 0
    if close:
      self.near_t = s.t
    if self.close_n >= CLOSE_FRAMES:
      self.close_t = s.t

  def _changes(self, s, la, lo, h, blinker):
    """The lane changes that were really made, by the car or by hand, toward a blinker that was on."""
    mid = (float(s.lines[1].y[0]) + float(s.lines[2].y[0])) / 2.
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
          if self.jump_hold[side] <= 0 and any(q[7 if side == LEFT else 8] for q in self.recent):
            self._note(side, middle[3:7], "hand")
          self.jump_hold[side] = JUMP_AGAIN_FRAMES

  def _note(self, side, where, by):
    d, la, lo, h = where
    self.changes[side] = [c for c in self.changes[side] if self.d - c["d"] < APPROACH_M + 200.] + [{"d": d, "la": la, "lo": lo, "h": h, "by": by}]

  # *** what it would do ***

  def conditions(self, s, side):
    """Everything but the place, by name. The car's own limits (speed, distance, blind spot) are the ones of equinox_desire.py."""
    q = self.sides[side]
    on = {
      "atc": s.atc_type.startswith((f"atc {side}", f"turn {side}")) and "cancel" not in s.atc_type,
      "blinker": self.blinker_s[side] >= BLINKER_S,
      "speed": s.v >= SPEED_MIN,
      "dist": TURN_DIST_MIN < s.dist <= TURN_DIST_MAX,
      "bsm": q.bsd_hold_counter <= 0,
      "steer": bool(s.lat_active),
    }
    if side == RIGHT:
      on["lane"] = q.room or self.edge_n[RIGHT] >= EDGE_FRAMES
    else:
      on["was_close"] = s.t - self.close_t <= LEFT_CLOSE_S
      on["lane"] = self.edge_n[LEFT] >= EDGE_FRAMES
    return on

  def _decide(self, s, side, la, lo, h):
    if not s.atc_type.startswith((f"atc {side}", f"turn {side}")) or math.isnan(la):
      return self._leave(s, side)
    if self.places_side != side or abs(self.d - self.places_at) > 200.:
      self.places, self.places_at, self.places_side = self.memory.near(side, la, lo), self.d, side
      self.where = {k: np.array([c[k] for _, c in self.places]) for k in ("la", "lo", "h")}
      self.unjudged = list(self.places)
    if self.unjudged:                # one a frame, from NEAR_M on: they are all judged long before the car is there
      self.memory.judge(*self.unjudged.pop())
    here = None
    if self.places:
      here = next((self.places[k] for k in np.flatnonzero(_in_zone(_relative(la, lo, h, self.where)))
                   if self.memory.judged(*self.places[k]) and self.memory.known(*self.places[k])), None)
    if here is None:
      return self._leave(s, side)
    if self.blinker_s[side] <= 0.:
      return None
    on = self.conditions(s, side)
    if self.watch[side] is None:
      self.watch[side] = {"n": 0, **dict.fromkeys(on, 0)}
    w = self.watch[side]
    w["n"] += 1
    for k, ok in on.items():
      w[k] += ok
    if all(on.values()) and not self.said[side]:
      self.said[side] = True
      visit, change = here
      yes, no = self.memory.judge(visit, change)
      self.woulds[side].append({"d": self.d, "place": here})
      q = self.sides[side]
      self._write(s, "would", side=side, yes=yes, no=no, dist=round(s.dist), kph=round(s.v * 3.6), edge=round(q.dist_to_edge, 1),
                  changing=int(s.lane_change), pressed=bool(s.pressed))
    return None

  def _leave(self, s, side):
    """A remembered place went by with the blinker on: if it would not have started there, which condition was never (or how seldom) met."""
    w, self.watch[side] = self.watch[side], None
    if w is not None and not self.said[side]:
      n = w.pop("n")
      self._write(s, "pass", side=side, frames=n, met={k: round(c / n, 2) for k, c in w.items() if c < n})

  # *** the turn itself, and what it teaches ***

  def _turn(self, s):
    if s.info in (1, 2) and s.dist <= POINT_M:
      self.pending = (LEFT if s.info == 1 else RIGHT, self.d + s.dist)
    if self.pending is None:
      return
    side, point = self.pending
    if self.d > point + TURN_WITHIN_M:
      self.pending = None
      self._no_turn(s, side)
      return
    # the heading over the last stretch of road
    first = next((p for p in self.points if self.d - p[0] <= TURN_WITHIN_M and p[0] > self.last_corner), None)
    if first is None:
      return
    turned = (self.th - first[4]) * SIGN[side]
    if math.degrees(turned) < TURN_DEG:
      return
    corner = next((p[0] for p in self.points if p[0] >= first[0] and (p[4] - first[4]) * SIGN[side] >= turned / 2.), self.d)
    self._learn(s, side, corner)
    self.last_corner = self.d
    t = self.t
    fix, heading, recent = self.fix, self.heading, self.recent
    self._drop()
    self.t, self.fix, self.heading, self.recent = t, fix, heading, recent

  def _no_turn(self, s, side):
    if self.woulds[side]:
      self._write(s, "no_turn", side=side, woulds=len(self.woulds[side]), changed=len(self.changes[side]))
    self.woulds[side] = []

  def _learn(self, s, side, corner):
    self._leave(s, side)
    start = max(corner - APPROACH_M, self.last_corner + AFTER_TURN_M)
    col = 5 if side == LEFT else 6
    points = [(p[0] - corner, p[1], p[2], p[3], p[4], p[col], p[7]) for p in self.points if start <= p[0] <= corner - CORNER_CLEAR_M]
    changes = [{**c, "s": c["d"] - corner} for c in self.changes[side] if start <= c["d"] <= corner - CORNER_CLEAR_M]
    cars = [c["s"] for c in changes if c["by"] == "car"]
    changes = [c for c in changes if c["by"] == "car" or not any(-15. < c["s"] - k < 90. for k in cars)]
    if len(points) < 4:
      return
    kept = [{k: (c[k] if k == "by" else round(c[k], 7 if k in ("la", "lo") else 1)) for k in ("s", "la", "lo", "h", "by")}
            for c in changes if not math.isnan(c["la"])]
    visit = Visit(side, points, kept, s.when)

    results = []
    for w in self.woulds[side]:
      at = w["d"] - corner
      v, c = w["place"]
      made = [k["s"] for k in changes]
      apart = None
      if any(at - MATCH_BEFORE_M <= k <= at + MATCH_AFTER_M for k in made):
        verdict = "right"
      else:                    # the driver changed lanes long after, long before, or not at all
        verdict = "early" if any(k > at for k in made) else "late" if made else "wrong"
        if side == LEFT:       # the camera may have missed it: the way the car took says it
          apart = self.memory.apart_from(visit, v, c)
          if apart is not None and apart <= SAME_PATH_M:
            verdict = "right"
          elif apart is None and verdict == "wrong":
            verdict = "unknown"
      results.append({"at": round(-at), "is": verdict, **({"apart": round(apart, 1)} if apart is not None else {})})
    blinker = [-p[0] for p in points if p[5]]
    early = bool(blinker) and max(blinker) > EARLY_BLINKER_M
    if early or results or changes:
      self._write(s, "turn", side=side, woulds=results, changed=[[round(-c["s"]), c["by"]] for c in changes],
                  blinker=round(max(blinker)) if blinker else 0, visits=len(self.memory.visits))
    if early:
      self.memory.add(visit)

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
    left_bsm=bool(cs.leftBlindspot), right_bsm=bool(cs.rightBlindspot), pressed=bool(cs.steeringPressed), lat_active=bool(sm["carControl"].latActive),
    lane_change=int(m.meta.laneChangeState.raw), lines=list(m.laneLines), probs=[float(p) for p in m.laneLineProbs], edges=list(m.roadEdges),
    atc_type=str(navi.atcType) if fresh else "", info=int(navi.xTurnInfo) if fresh else 0, dist=float(navi.xDistToTurn) if fresh else 0., gps=gps)


# *** on the car: a thread of equinox_nda ***

ERRORS_MAX = 5


def append_log(line, path=LOG_PATH):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  if os.path.exists(path) and os.path.getsize(path) > LOG_MAX_BYTES:
    os.replace(path, path + ".1")
  with open(path, "a") as f:
    f.write(line + "\n")


def record(sm, gps_service, lane, frames=None):
  """Feeds the messages to `lane` until it has failed ERRORS_MAX times. frames: stop after so many updates (tests)."""
  errors = 0
  while errors < ERRORS_MAX and (frames is None or frames > 0):
    frames = None if frames is None else frames - 1
    try:
      sm.update(1000)
      if sm.updated["modelV2"]:
        s = read_sample(sm, time.monotonic(), gps_service, time.time())
        if s is not None:
          lane.update(s)
    except Exception as e:
      errors += 1
      print(f"equinox_lane_memory: {type(e).__name__}: {e}" + (", stopped" if errors >= ERRORS_MAX else ""))
      time.sleep(.1)
  return errors


def recorder():
  """The thread. Whatever goes wrong ends the recording and nothing else."""
  try:
    import cereal.messaging as messaging
    from openpilot.common.gps import get_gps_location_service
    from openpilot.common.params import Params

    gps_service = get_gps_location_service(Params())
    lane = LaneMemory(log=append_log)
    lane.memory.load()
    record(messaging.SubMaster(["modelV2", "carState", "carControl", "controlsState", "equinoxNavi", gps_service], poll="modelV2"), gps_service, lane)
  except Exception as e:
    print(f"equinox_lane_memory: off: {type(e).__name__}: {e}")
