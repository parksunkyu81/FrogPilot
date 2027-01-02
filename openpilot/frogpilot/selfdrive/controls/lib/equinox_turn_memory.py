"""Equinox custom: remembers, corner by corner, where the car really starts to turn at a navigation turn.

docs/equinox/turn_memory_design.md. The turn desire starts a set distance before the navigation's point, but that point is not where a
car starts to turn: 14 m off at the median, and at some corners the desire came as the driver was turning already. Where the car turned
there before is known to about 3 m. So at a corner it knows, the memory says when the car is lead_m(v) before that place:
equinoxNavi.turnMemoryStart, with which equinox_desire.py starts the turn although the navigation's distance is still too long, up to
SOONER_MAX_M sooner than that distance would.

And until the car is that close, it says to wait: the navigation's distance alone does not start the turn at a corner it knows (WAIT).

Without a navigation turn ahead (no guidance, or the phone's packets stand still) the driver's blinker says which turn is meant, and at a
corner it knows the turn starts from that place alone (ALONE). On the way there it says that such a corner comes (AHEAD): for the guide and
the pin on the screen, it starts nothing.

All only with the driver's blinker on. How far the car steers stays the camera model's: following the way driven before was tried and was
worse (the design document, section 2).

With EquinoxTurnMemory On it does that, with Log it learns and writes down what it would have done, with Off nothing. Auto (the default) goes
from Log to On and back by itself, by what the log says (equinox_auto_switch.py): "sig" is how many metres before the turn its signal came,
"would" how many it would have been with the memory.

Files in /data/log/equinox (the first holds places the driver goes to: it stays on the device):

  turn_memory_corners.jsonl  every turn it learned from, and the corners it was told to forget
  turn_memory.jsonl          what happened, without coordinates: "turn" (a navigation turn was made), "forgot", "alone" (a known corner
                             without a navigation turn, the blinker on)

It runs as a thread of equinox_nda, not as a process of its own: openpilot refuses to engage while a managed process that should run
does not (processNotRunning), and this must not be able to do that. If the thread stops, turnMemoryStart stays 0.
"""
import json
import math
import os
import time
from collections import deque
from types import SimpleNamespace

import numpy as np

from openpilot.frogpilot.selfdrive.controls.lib.equinox_auto_switch import effective, generation
from openpilot.frogpilot.selfdrive.controls.lib.equinox_desire import turn_start_m

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
CORNERS_PATH = os.path.join(LOG_DIR, "turn_memory_corners.jsonl")
LOG_PATH = os.path.join(LOG_DIR, "turn_memory.jsonl")
LOG_MAX_BYTES = 1024 * 1024
LINES_MAX = 1000
VERSION = 1
VERSION_ALONE = 2                  # a line that a corner starts no turn without the navigation for now; older code leaves it out

OFF, LOG, ON, AUTO = 0, 1, 2, 3    # EquinoxTurnMemory. TurnMemory.mode is never AUTO (read_mode)
LEFT, RIGHT = "left", "right"
SIDE = {1: LEFT, 2: RIGHT}         # xTurnInfo
START = {LEFT: 1, RIGHT: 2}        # equinoxNavi.turnMemoryStart = equinox_desire BLINKER_LEFT / BLINKER_RIGHT
WAIT = {LEFT: 3, RIGHT: 4}         # the same field: a known corner, still too far to start (equinox_desire.TURN_MEMORY_WAIT)
ALONE = {LEFT: 5, RIGHT: 6}        # a known corner without a navigation turn: the blinker and the place start it (equinox_desire.TURN_MEMORY_ALONE)
AHEAD = {LEFT: 7, RIGHT: 8}        # the same, still on the way to it: only to be shown and said (equinox_atc.py, equinox_hud_data.cc)
SIGN = {LEFT: -1., RIGHT: 1.}      # curvature > 0 is to the right

# *** a corner: turns to the same side that began at the same place, coming the same way ***
CORNER_M, ASIDE_M, HEADING_DEG = 30., 15., 35.
TURNS_NEEDED = 2
NEWEST = 8                         # only so many, the newest, are looked at
SPREAD_M = 6.                      # they have to agree: half of them within this of the middle one

# *** when to start ***
LEAD_BASE_M, LEAD_S, LEAD_MIN_M, LEAD_MAX_M = 12., 2., 18., 30.
LATE_M = 8.                        # still said this far after the place
# 2026-12-29 (0000005e, the first drive with it On): it started two left turns 21 and 19 m sooner than the navigation's distance would have,
# 40 m before the car turned, and the driver pushed one back. In the replay of every drive (knowing only the drives before) this limit
# and NAV_MATCH_M leave 7 of the 8 late turns it had helped, and no signal it brings comes over 30 m before the car turns. Starting only
# where turn_start_m would be late was tried too: it left 2 of the 8, as the turn can also start late for other reasons.
SOONER_MAX_M = 10.                 # no further than this before turn_start_m
NAV_MAX_M = 100.
# The navigation's point has to lie where it lay before. It is this turn then, and the place is right: at both of those turns the point was
# 11-12 m further out than before and the place 12 m too early. 83 turns at known corners, 2026-11..12, 20 m before the place: with 30 m the place was more than
# 8 m too early at 3 of them and 90% were within 12.8 m; with 10 m at none of 69, and 9.9 m.
NAV_MATCH_M = 10.
# Without the navigation (ALONE) any instruction this close ahead keeps the memory out of it: with the blinker on for a turn 130 m ahead the
# car must not turn in at a corner it knows before that.
ALONE_NAV_M = 300.
ALONE_SIGNAL_S = .5                # the turn signal comes this soon after it was asked for
# AHEAD, 2027-01-01, every drive again: of 41 corners it told, 2 were lane changes (51 and 65 km/h) and 2 the turn just made, its blinker still on
# with the next corner 55 m ahead
AHEAD_SPEED_MAX = 45 / 3.6
AHEAD_TURNED_DEG = 30.             # the blinker has made its turn once the car has turned so far with it: until it starts the next one it tells nothing
SPEED_MAX = 38 / 3.6               # a turn desire ends at 40 km/h (TURN_ABORT_SPEED)
# Further than this before lead_m(v) the turn waits (2026-12-29, on request). The navigation starts it up to 60 m out, and the driver often
# has to push the car back into its lane then, which cancels the turn: 7 of the 18 turns with the blinker on that day. The margin is for a
# place that is remembered too late. In the replay of every drive 0, 5 and 10 m gave the same number of late signals; with 0 the memory
# started more turns itself and forgot 3 more corners as the driver pushed, with 10 hardly a cancel was saved.
WAIT_MARGIN_M = 5.

# *** a turn was made ***
POINT_M = 30.                      # the navigation's distance came down to this
WINDOW_BEFORE_M, WINDOW_AFTER_M = 60., 60.     # and this close to its point the car
TURN_DEG, TURN_M, START_DEG = 50., 60., 10.    # turned this far on this much road (a bend before it is not the turn). It began where it had turned START_DEG
APPROACH_FAR_M, APPROACH_NEAR_M = 60., 8.      # the way in, by which the place is measured
FIXES_MIN = 5
# One long turn is one turn: the next one to the same side begins only after STRAIGHT_M with less than STRAIGHT_DEG of turning. Until
# 2026-12-29 the second TURN_DEG of a turn of 100 deg and more was saved as a corner of its own, 8-40 m into the first one (42 of 306 lines).
STRAIGHT_M, STRAIGHT_DEG = 10., 5.
SAME_TURN_S = 6                    # so close after the line before, a line without "one" (saved before that) is the second half of that turn

# *** the turn's signal, for the log ***
SIGNAL_LAST_M = 15.                # a signal that comes further than this after the turn began is not its own
SIGNAL_FAR_M = 100.
BLINK_M = 20.                      # the blinker was on this close before it, and the car steered: else the turn was the driver's own

# *** it was wrong there ***
PUSH_BACK_S = .2
PASSED_M = 40.                     # that far past the place without turning

# *** GPS ***
GPS_DELAY_S = .2                   # the fix is this old when it comes (measured, 2026-12-28)
GPS_MAX_AGE_S = 1.
GPS_MAX_ERROR_M = 8.
GPS_LAST_S = 1.5                   # the fixes of this long, each moved on by the wheels, give the place the car is at
BEARING_SPEED_MIN = 2.
M_PER_DEG = 111320.
NEAR_LA, NEAR_LO = .002, .003      # [deg], over 200 m: further corners are not looked at, which keeps many of them cheap

STEP_M = .25
KEEP_M = 220.
GAP_S = .5


def lead_m(v):
  return min(LEAD_MAX_M, max(LEAD_MIN_M, LEAD_BASE_M + LEAD_S * max(0., v)))


def _wrap(deg):
  return (deg + 180.) % 360. - 180.


def _seen_from(la, lo, h, la2, lo2):
  """(la2, lo2) seen from (la, lo) with heading h [deg]: metres ahead, metres to the right."""
  y, x, r = (la2 - la) * M_PER_DEG, (lo2 - lo) * M_PER_DEG * np.cos(np.radians(la)), np.radians(h)
  return x * np.sin(r) + y * np.cos(r), x * np.cos(r) - y * np.sin(r)


def _mean_heading(h):
  r = np.radians(h)
  return float(np.degrees(np.arctan2(np.sin(r).mean(), np.cos(r).mean())) % 360.)


class Corner:
  """The turns made at one place, the newest last."""

  def __init__(self, turn):
    self.side, self.turns = turn["side"], [turn]
    self.alone_after = 0                                         # so many more turns until it may start one without the navigation
    self._look()

  @property
  def alone(self):
    return self.alone_after <= 0

  def add(self, turn):
    self.alone_after -= 1
    self.turns = (self.turns + [turn])[-NEWEST:]
    self._look()

  def _look(self):
    last = self.turns[-1]
    self.la, self.lo, self.h = last["la"], last["lo"], last["h"]
    ahead = np.array([_seen_from(self.la, self.lo, self.h, q["la"], q["lo"])[0] for q in self.turns])
    self.place = float(np.median(ahead))                         # ahead of the newest turn's own
    self.spread = float(np.median(np.abs(ahead - self.place)))
    nav = [q["nav"] for q in self.turns if q["nav"] is not None]
    self.nav = float(np.median(nav)) if nav else None            # the navigation's point, from where the turns began

  @property
  def ready(self):
    return len(self.turns) >= TURNS_NEEDED and self.spread <= SPREAD_M

  def near(self, la, lo):
    return abs(la - self.la) < NEAR_LA and abs(lo - self.lo) < NEAR_LO

  def is_at(self, side, la, lo, h):
    if side != self.side or not self.near(la, lo):
      return False
    ahead, aside = _seen_from(self.la, self.lo, self.h, la, lo)
    return abs(ahead) < CORNER_M and abs(aside) < ASIDE_M and abs(_wrap(h - self.h)) < HEADING_DEG

  def left(self, la, lo):
    """Metres from here to where the turn begins, and metres aside of the way in."""
    ahead, aside = _seen_from(la, lo, self.h, self.la, self.lo)
    return ahead + self.place, np.abs(aside)


class Memory:
  def __init__(self, path=CORNERS_PATH):
    self.path, self.corners = path, []

  def load(self):
    if not self.path or not os.path.exists(self.path):
      return
    with open(self.path, encoding="utf8", errors="replace") as f:
      text = f.read()
    if text and not text.endswith("\n"):               # the power went off while a line was written: the next one starts its own
      with open(self.path, "a") as f:
        f.write("\n")
    lines = text.splitlines()
    self.set(lines[-LINES_MAX:])
    if len(lines) > LINES_MAX * 5 // 4:
      tmp = self.path + ".tmp"
      with open(tmp, "w") as f:
        f.write("".join(q + "\n" for q in lines[-LINES_MAX:]))
      os.replace(tmp, self.path)

  def set(self, lines):
    self.corners, before = [], None
    for line in lines:
      try:
        q = json.loads(line)
        if q["v"] == VERSION_ALONE:
          self._not_alone(q)
          continue
        if q["v"] != VERSION or q["side"] not in (LEFT, RIGHT) or not all(math.isfinite(float(q[k])) for k in ("la", "lo", "h")):
          continue
        if q["nav"] is not None:
          q["nav"] = float(q["nav"])
        if not q.get("forget"):
          half = before is not None and before["side"] == q["side"] and 0 <= q["when"] - before["when"] <= SAME_TURN_S and not q.get("one")
          before = q
          if half:
            continue
        self._file(q)
      except (ValueError, KeyError, TypeError):
        continue

  def find(self, side, la, lo, h):
    """The nearest corner there, or None."""
    near = [c for c in self.corners if c.is_at(side, la, lo, h)]
    return min(near, key=lambda c: abs(_seen_from(c.la, c.lo, c.h, la, lo)[0] - c.place)) if near else None

  def _file(self, q):
    corner = self.find(q["side"], q["la"], q["lo"], q["h"])
    if q.get("forget"):
      if corner is not None:
        self.corners.remove(corner)
    elif corner is None:
      self.corners.append(Corner(q))
    else:
      corner.add(q)

  def _not_alone(self, q):
    corner = self.find(q["side"], q["la"], q["lo"], q["h"])
    if corner is not None:
      corner.alone_after = TURNS_NEEDED                          # as a corner that was forgotten

  def not_alone(self, q):
    self._not_alone(q)
    self._save(q)

  def add(self, q):
    self._file(q)
    self._save(q)

  def _save(self, q):
    if self.path:
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      with open(self.path, "a") as f:
        f.write(json.dumps(q, separators=(",", ":")) + "\n")


class TurnMemory:
  """Fed one sample per model frame (read_sample)."""

  def __init__(self, path=CORNERS_PATH, log=None, mode=LOG):
    self.memory, self.log, self.mode = Memory(path), log or (lambda line: None), mode
    self.gen = 0                     # equinox_auto_switch.py counts only the lines with its number
    self.t = None
    self._drop()

  def _drop(self):
    """What it kept of the road behind is of no use after a gap."""
    self.d = self.yaw = 0.
    self.road = deque()              # (d, yaw) every STEP_M
    self.fixes = deque()             # (d, t, la, lo, bearing or nan)
    self.fix_t = 0.
    self.points = []                 # navigation points: [side, d of the point, how close it came]
    self.turned_d = -1e9             # the last turn ended here
    self.turning = None              # its side, until it has ended
    self.here = None                 # the corner ahead, while its instruction is up: {corner, left, start, ...}
    self.alone_last = None, -1e9     # the corner of the last turn started without the navigation, and where
    self.alone_made = None, -1e9     # the corner of the last turn made so, and where
    self.by_blinker = None           # the same without a navigation turn: {corner, at, start, ...}
    self.latched = 0
    self.blinker, self.blinker_yaw = 0, 0.   # the driver's, and the heading when it came on
    self.signals = deque(maxlen=4)   # [START of the side, d it came, d it was last there]
    self.asked = {}                  # START of the side: d its blinker was last on while the car steers
    self.stop()

  def stop(self):
    self.go, self.wait, self.alone, self.ahead, self.left = 0, 0, 0, 0, 0.

  @property
  def out(self):
    """equinoxNavi.turnMemoryStart"""
    return self.go or self.wait or self.alone or self.ahead

  def update(self, s):
    dt = 0. if self.t is None else s.t - self.t
    if self.t is not None and not 0. <= dt < GAP_S:
      self._drop()
      dt = 0.
    self.t = s.t
    self.d += max(0., s.v) * dt
    self.yaw += math.degrees(s.curvature * s.v * dt)
    if not self.road or self.d - self.road[-1][0] >= STEP_M:
      self.road.append((self.d, self.yaw))
    self._fix(s)
    while self.d - self.road[0][0] > KEEP_M:
      self.road.popleft()
    while self.fixes and self.d - self.fixes[0][0] > KEEP_M:
      self.fixes.popleft()
    self._point(s)
    self._signal(s)
    self._ahead(s, dt)
    self._without_navigation(s, dt)
    self._made(s)
    self.latched = s.latched

  def _fix(self, s):
    g = s.gps
    if g is None or g.t == self.fix_t or not g.ok or not 0. < g.error <= GPS_MAX_ERROR_M or s.t - g.t > GPS_MAX_AGE_S:
      return
    self.fix_t = g.t
    self.fixes.append((self.d - s.v * (GPS_DELAY_S + s.t - g.t), s.t, g.la, g.lo, g.bearing if g.speed >= BEARING_SPEED_MIN else math.nan))

  def _signal(self, s):
    if s.latched and s.latched != self.latched:
      self.signals.append([s.latched, self.d, self.d])
    elif s.latched and self.signals:
      self.signals[-1][2] = self.d
    blinker = getattr(s, "blinker", 0)
    if blinker and getattr(s, "steers", True):
      self.asked[blinker] = self.d

  def _signal_of(self, side, start, h):
    """(metres before the turn began that its signal came, the same had the memory been used). None: there was none."""
    on = next((a for q, a, b in reversed(self.signals) if q == START[side] and a < start + SIGNAL_LAST_M and b > start - SIGNAL_FAR_M), None)
    would = on
    if h is not None:
      if on is not None and h["wait"] is not None:
        would = max(on, h["wait"])                        # the navigation's distance would have had to wait
      if h["start"] is not None and (would is None or h["start"] < would):
        would = h["start"]
    return tuple(None if d is None else round(start - d, 1) for d in (on, would))

  def _point(self, s):
    side = SIDE.get(s.info)
    if side is None or not 0. < s.dist <= NAV_MAX_M:
      return
    at = self.d + s.dist
    if self.points and self.points[-1][0] == side and abs(self.points[-1][1] - at) < 25.:
      self.points[-1][1:] = [at, min(self.points[-1][2], s.dist)]
    else:
      self.points = (self.points + [[side, at, s.dist]])[-3:]

  # *** the way in ***

  def _corner_ahead(self, s, side, dist=None):
    """(the known corner to that side on the way, metres to where the turn begins) or (None, None). dist: to the navigation's point, which
    has to lie where it lay before. None: there is none."""
    corner = left = None
    recent = [f for f in self.fixes if s.t - f[1] <= GPS_LAST_S]
    if recent:
      heading = next((f[4] for f in reversed(self.fixes) if not math.isnan(f[4])), None)
      a = np.array([f[:4] for f in recent])
      for c in self.memory.corners if heading is not None else []:
        if c.side != side or not c.near(*recent[-1][2:4]) or not c.ready or abs(_wrap(heading - c.h)) > HEADING_DEG:
          continue
        ahead, aside = c.left(a[:, 2], a[:, 3])
        ahead = float(np.median(ahead - (self.d - a[:, 0])))
        if -PASSED_M < ahead < NAV_MAX_M and np.median(aside) < ASIDE_M and (c.nav is None or dist is None or abs(dist - ahead - c.nav) < NAV_MATCH_M) and \
           (left is None or abs(ahead) < abs(left)):
          corner, left = c, ahead
    return corner, left

  def _ahead(self, s, dt):
    side = SIDE.get(s.info)
    self.stop()
    corner, left = self._corner_ahead(s, side, s.dist) if side is not None and 0. < s.dist <= NAV_MAX_M else (None, None)
    if corner is not None:
      if self.here is None or self.here["corner"] is not corner:
        self.here = {"corner": corner, "said": None, "start": None, "wait": None, "refused": False, "used": False, "push_t": 0.}
      self.here["at"] = self.d + left
      if s.pressed and (s.torque < 0. if side == LEFT else s.torque > 0.) and self.asked.get(START[side]) == self.d:
        self.here["refused"] = True                        # pushed the other way: a turn is cancelled by that, and would not start again
      self.left = left
      if s.v <= SPEED_MAX and -LATE_M < left <= lead_m(s.v) and s.dist <= turn_start_m(s.v, right=side == RIGHT) + SOONER_MAX_M:
        self.here["said"] = self.d if self.here["said"] is None else self.here["said"]
        if self.here["start"] is None and not self.here["refused"] and self.asked.get(START[side]) == self.d:
          self.here["start"] = self.d                      # said with the blinker on and the steering working: here it starts the turn
        self.go = START[side] if self.mode == ON else 0
      elif left > lead_m(s.v) + WAIT_MARGIN_M:
        self.here["wait"] = self.d
        self.wait = WAIT[side] if self.mode == ON else 0
    if self.here is not None:
      self._watch(s, dt)

  def _watch(self, s, dt):
    """After it started a turn: the driver pushing back, or no turn there."""
    h = self.here
    side = h["corner"].side
    if s.latched == START[side] and self.latched != s.latched and self.go and s.dist > turn_start_m(s.v, right=side == RIGHT):
      h.update(used=True, yaw=self.yaw)
    if not h["used"]:
      if self.d - h["at"] > PASSED_M:
        self.here = None
      return
    against = s.pressed and (s.torque < 0. if side == LEFT else s.torque > 0.)
    before = (self.yaw - h["yaw"]) * SIGN[side] < START_DEG
    h["push_t"] = h["push_t"] + dt if against and before else 0.
    why = "pushed back" if h["push_t"] >= PUSH_BACK_S else "no turn" if self.d - h["at"] > PASSED_M else None
    if why is not None:
      self._forget(s, h["corner"], why)

  # *** the same without a navigation turn ***

  def _without_navigation(self, s, dt):
    """The driver's blinker in place of the navigation."""
    side = SIDE.get(getattr(s, "blinker", 0))
    told = s.info > 0 and 0. < s.dist <= ALONE_NAV_M
    blinker = getattr(s, "blinker", 0)
    if blinker != self.blinker:
      self.blinker, self.blinker_yaw = blinker, self.yaw
    h = self.by_blinker
    if h is not None and h["used"] and not told:
      side = h["corner"].side                              # the turn it started, until it is made
    corner, left = self._corner_ahead(s, side) if side is not None and not told else (None, None)
    if h is not None and h["start"] is not None and corner is not h["corner"]:
      corner = None                                        # the next corner only once this turn is made (two lefts 55 m apart)
    if corner is not None and corner is self.alone_made[0] and self.d - self.alone_made[1] < PASSED_M:
      corner = None                                        # just made, the GPS still shows the way in
    if corner is not None and corner.alone:
      if h is None or h["corner"] is not corner:
        h = self.by_blinker = {"corner": corner, "start": None, "refused": False, "used": False, "steered": False, "yaw": self.yaw, "push_t": 0.,
                               "pushed": False, "said_t": -1e9}
      h["at"] = self.d + left
      close = -LATE_M < left <= lead_m(s.v)
      # Further out the hand may still unwind the turn before (0000006c 1167 s, 56 m before the next)
      h["refused"] |= close and s.pressed and (s.torque < 0. if side == LEFT else s.torque > 0.)
      # Once the car steered with this blinker on: at a crawl, where it does not, the guide and the pin stay
      h["steered"] |= self.asked.get(START[side]) == self.d
      fresh = (self.yaw - self.blinker_yaw) * SIGN[side] < AHEAD_TURNED_DEG
      if h["steered"] and blinker == START[side] and fresh and s.v <= AHEAD_SPEED_MAX and not h["refused"] and left > 0.:
        self.ahead, self.left = AHEAD[side], left
      # Steering on now, not only for the turn: under 10 km/h with it off the driver parks (0000002c 2325 s)
      if self.asked.get(START[side]) == self.d and not h["refused"] and s.v <= SPEED_MAX and close:
        if h["start"] is None:
          h.update(start=self.d, yaw=self.yaw)
        if self.mode == ON:
          self.alone, self.left, h["said_t"] = ALONE[side], left, s.t
    if h is not None:
      self._watch_alone(s, dt, h)

  def _watch_alone(self, s, dt, h):
    """What came of it. Pushed back, or no turn: this corner starts nothing without the navigation until TURNS_NEEDED more turns there. With it, it stays as it
    is:
    that the driver goes another way here tells nothing about where the turn begins."""
    side = h["corner"].side
    if s.latched == START[side] and self.latched != s.latched and s.t - h["said_t"] < ALONE_SIGNAL_S:
      h["used"], self.alone_last = True, (h["corner"], self.d)
    turned = (self.yaw - h["yaw"]) * SIGN[side] if h["start"] is not None else 0.
    against = s.pressed and (s.torque < 0. if side == LEFT else s.torque > 0.)
    h["push_t"] = h["push_t"] + dt if h["used"] and against and turned < START_DEG else 0.
    h["pushed"] |= h["push_t"] >= PUSH_BACK_S
    # A push that did not end the signal was none against the turn: some swing out before a tight one (0000006c 1181 s)
    end = "turned" if turned >= TURN_DEG else "pushed back" if h["pushed"] and s.latched != START[side] else "no turn" if self.d - h["at"] > PASSED_M else None
    if end is None:
      return
    self.by_blinker = None
    if end == "turned":
      self.alone_made = h["corner"], self.d
    if self.alone or self.ahead:
      self.alone, self.ahead, self.left = 0, 0, 0.
    if h["start"] is None:
      return
    if h["used"] and end != "turned":
      c = h["corner"]
      self.memory.not_alone({"v": VERSION_ALONE, "side": side, "when": s.when, "la": c.la, "lo": c.lo, "h": c.h, "why": end})
    self._write(s, "alone", side=side, turns=len(h["corner"].turns), end=end, used=h["used"], said=round(h["at"] - h["start"], 1))

  def _forget(self, s, corner, why):
    self.here = None
    self.stop()
    if corner in self.memory.corners:
      self.memory.add({"v": VERSION, "side": corner.side, "when": s.when, "la": corner.la, "lo": corner.lo, "h": corner.h, "nav": None, "forget": why})
      self._write(s, "forgot", side=corner.side, why=why)

  # *** the turn was made ***

  def _made(self, s):
    if self.turning is not None:
      then = next((yaw for d, yaw in reversed(self.road) if self.d - d >= STRAIGHT_M), None)
      if then is None or (self.yaw - then) * SIGN[self.turning] >= STRAIGHT_DEG:
        self.turned_d = self.d
      else:
        self.turning = None
    for p in list(self.points):
      side, at, near = p
      if self.d - at > WINDOW_AFTER_M:
        self.points.remove(p)
      elif near <= POINT_M and self.d >= at - WINDOW_BEFORE_M and self._learn(s, side, at):
        self.points.remove(p)
        self.turned_d, self.turning = self.d, side
        self.here = None
        return

  def _learn(self, s, side, at):
    lo = max(at - WINDOW_BEFORE_M, self.turned_d, self.d - TURN_M)
    road = np.array([q for q in self.road if q[0] >= lo])
    if len(road) < 5:
      return False
    turned = (road[:, 1] - road[0, 1]) * SIGN[side]
    low = int(np.argmin(turned))
    if turned[-1] - turned[low] < TURN_DEG:
      return False
    start = float(road[low + int(np.argmax(turned[low:] - turned[low] > START_DEG)), 0])

    h, used = self.here, bool(self.here and self.here["used"])
    known = h is not None and h["corner"].side == side
    event = {"side": side, "nav": round(at - start, 1), "turns": len(h["corner"].turns) if known else 0}
    if known:                                       # where it thought the turn begins, and where it said so: from the real one
      event.update(off=round(h["at"] - start, 1), said=None if h["said"] is None else round(start - h["said"], 1), used=used)
      event["sig"], would = self._signal_of(side, start, h)
      if self.mode != ON:
        event["would"] = would
      event["blink"] = self.asked.get(START[side], -1e9) >= start - BLINK_M
    visit = self._place(side, start, at, s)
    if visit is None:
      event["learned"] = False
    elif used or self._began_alone(visit):          # the car began it for the memory: learning from that would move the place, turn by turn
      event["learned"] = False
    else:
      self.memory.add(visit)
      event["learned"] = True
    self._write(s, "turn", **event)
    return True

  def _began_alone(self, visit):
    corner, d = self.alone_last
    return corner is not None and self.d - d < TURN_M + LEAD_MAX_M and corner.is_at(visit["side"], visit["la"], visit["lo"], visit["h"])

  def _place(self, side, start, at, s):
    """The straight way in, carried on to where the turn began: one fix alone would be worse, most of all after a stop."""
    f = np.array([q for q in self.fixes if APPROACH_NEAR_M <= start - q[0] <= APPROACH_FAR_M])
    if len(f) < FIXES_MIN or np.isnan(f[:, 4]).all():
      return None
    h = _mean_heading(f[~np.isnan(f[:, 4]), 4])
    left, r = start - f[:, 0], math.radians(h)
    la = float(np.median(f[:, 2] + left * math.cos(r) / M_PER_DEG))
    lo = float(np.median(f[:, 3] + left * math.sin(r) / (M_PER_DEG * math.cos(math.radians(la)))))
    return {"v": VERSION, "side": side, "when": s.when, "la": round(la, 7), "lo": round(lo, 7), "h": round(h, 1), "nav": round(at - start, 1), "one": 1}

  def _write(self, s, event, **kw):
    self.log(json.dumps({"t": round(s.t, 2), "when": s.when, "event": event, **kw, "mode": self.mode, "gen": self.gen}, separators=(",", ":")))


class Gps(SimpleNamespace):
  """t: when it came (boot time), la, lo, error: horizontal accuracy [m], ok: has a fix, speed [m/s], bearing [deg]"""


def _steers(controls):
  """Whether the steering control is on."""
  state = controls.lateralControlState
  return bool(getattr(state, state.which()).active)


def read_sample(sm, now, gps_service, wall):
  """What TurnMemory reads, from the messages."""
  cs, navi, g = sm["carState"], sm["equinoxNavi"], sm[gps_service]
  fresh = now - sm.recv_time["equinoxNavi"] < .5
  gps = Gps(t=sm.recv_time[gps_service], la=float(g.latitude), lo=float(g.longitude), error=float(g.horizontalAccuracy), ok=bool(g.hasFix),
            speed=float(g.speed), bearing=float(g.bearingDeg)) \
    if sm.recv_time[gps_service] > 0. else None
  return SimpleNamespace(
    t=now, when=int(wall), v=float(cs.vEgo), curvature=float(sm["controlsState"].curvature), pressed=bool(cs.steeringPressed), torque=float(cs.steeringTorque),
    latched=int(sm["equinoxModel"].equinoxTurnLatched), blinker=1 if cs.leftBlinker else 2 if cs.rightBlinker else 0,
    steers=_steers(sm["controlsState"]), info=int(navi.xTurnInfo) if fresh else 0, dist=float(navi.xDistToTurn) if fresh else 0., gps=gps)


# *** on the car: a thread of equinox_nda ***

ERRORS_MAX = 5
MODE_EVERY_S = 2.
NOTHING = (0, 0., -1e9)
# (START, WAIT, ALONE or AHEAD of the turn's side, metres to where it begins, when this was so): from the thread to equinox_nda's loop
_state = NOTHING


def state(now):
  """equinoxNavi.turnMemoryStart, turnMemoryDist. Nothing once the thread is late or gone."""
  *what, t = _state
  return tuple(what) if 0. <= now - t < .3 else NOTHING[:-1]


def read_mode(params):
  try:
    v = params.get("EquinoxTurnMemory", return_default=True)
    v = LOG if v is None or str(v) == "" else int(v)
    if v == AUTO:
      return effective("turns", v, LOG_DIR)
    return v if v in (OFF, LOG, ON) else LOG
  except Exception:        # a key this build does not know, or no number
    return LOG


def append_log(line, path=LOG_PATH):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  if os.path.exists(path) and os.path.getsize(path) > LOG_MAX_BYTES:
    os.replace(path, path + ".1")
  with open(path, "a") as f:
    f.write(line + "\n")


def record(sm, gps_service, turns, params=None, frames=None):
  """Feeds the messages to `turns` until it has failed ERRORS_MAX times. frames: stop after so many updates (tests)."""
  global _state
  errors, mode_t = 0, -1e9
  while errors < ERRORS_MAX and (frames is None or frames > 0):
    frames = None if frames is None else frames - 1
    try:
      sm.update(1000)
      now = time.monotonic()
      if params is not None and now - mode_t > MODE_EVERY_S:
        mode_t, turns.mode, turns.gen = now, read_mode(params), generation("turns", LOG_DIR)      # they change with the ignition off only
      if turns.mode == OFF:
        _state = NOTHING
        turns.stop()
      elif sm.updated["equinoxModel"]:
        turns.update(read_sample(sm, now, gps_service, time.time()))
        _state = (turns.out, turns.left, now)
    except Exception as e:
      errors += 1
      _state = NOTHING
      turns.stop()
      print(f"equinox_turn_memory: {type(e).__name__}: {e}" + (", stopped" if errors >= ERRORS_MAX else ""))
      time.sleep(.1)
  _state = NOTHING
  return errors


def recorder():
  """The thread. Whatever goes wrong ends the memory and nothing else."""
  try:
    import openpilot.cereal.messaging as messaging
    from openpilot.common.gps import get_gps_location_service
    from openpilot.common.params import Params

    params = Params()
    gps_service = get_gps_location_service(params)
    turns = TurnMemory(log=append_log)
    turns.memory.load()
    record(messaging.SubMaster(["equinoxModel", "carState", "controlsState", "equinoxNavi", gps_service], poll="equinoxModel"), gps_service, turns, params)
  except Exception as e:
    print(f"equinox_turn_memory: off: {type(e).__name__}: {e}")
