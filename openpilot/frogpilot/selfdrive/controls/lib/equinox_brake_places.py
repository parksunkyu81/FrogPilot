"""Equinox custom: remembers where the driver brakes, so engine braking can start there earlier (docs/equinox/brake_places_design.md).

openpilot cannot brake on this car, so every junction, alley and bend the car slows for is the driver's foot. On roads driven before, the
earlier drives tell where that was. This module writes down, every POINT_M of road, how far it was from there to the driver's next brake.
Coming the same way again it looks up the earlier passes and says which share of them braked within the next AHEAD_S seconds.

It touches no pedal. The share goes to equinox_engine_brake.py as one more cue, which counts only while the driving model sees some chance of a
brake as well (PLACE_PROB there). So the pedal is eased as by any other cue: never taken off, never raised, let go at a touch of a pedal.

EquinoxBrakePlaces: Off does nothing, Log learns and writes down what it would have done, On uses it, Auto (the default) goes from Log to On and
back by itself, by what the log says (equinox_auto_switch.py).

Files in /data/log/equinox (the first holds places the driver goes to: it stays on the device, never commit it):

  brake_places.bin    16 bytes per point (POINT), appended to while driving. Deleting it forgets everything
  brake_places.jsonl  one line per cue, without coordinates, and what the driver did about it. With "other" the opposite: a road it knows
                      where it expected no brake, though all else was as for a cue. How often the driver brakes there is what a cue has to beat
"""
import json
import math
import os
import threading
from collections import deque
from types import SimpleNamespace

import numpy as np

from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_switch

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
PLACES_PATH = os.path.join(LOG_DIR, "brake_places.bin")
LOG_PATH = os.path.join(LOG_DIR, "brake_places.jsonl")
LOG_MAX_BYTES = 1024 * 1024

OFF, LOG, ON = 0, 1, 2           # EquinoxBrakePlaces

# *** a point of road, as stored ***
POINT = np.dtype([("la", "<i4"), ("lo", "<i4"), ("when", "<u4"), ("h", "u1"), ("brake", "u1"), ("version", "<u2")])   # 1e-7 deg, start of the drive, 2 deg, m
VERSION = 1
NO_BRAKE = 255
POINT_M = 10.
BRAKE_MAX_M = 150.               # a brake further than this from a point is not that point's
POINTS_MAX = 400000              # the newest are kept: 4000 km, 6.4 MB
WRITE_POINTS = 32
CLOCK_VALID = 1.7e9              # before the clock is set nothing is stored

# *** the same place: this near, coming the same way ***
NEAR_M, HEADING_DEG = 12., 30.
PASSES_MIN, PASSES_MAX = 2, 10   # so many earlier drives are needed; only the newest are asked
LOOK_M = 5.
CELL_LA, CELL_LO = 3000, 3800    # 1e-7 deg, some 33 m each

# *** the cue ***
AHEAD_S = 8.
SHARE_RANGE = (0.4, 0.8)         # share of the passes that braked: strength 0 to 1

# A pass where this feature eased the pedal, the car slowed and no brake was needed says nothing against the place: it is not stored. Else
# every success would talk the memory out of it. If the driver pressed the gas, or the car did not slow, it counts as a pass without a brake.
SLOWED_MS = 5. / 3.6

GPS_DELAY_S = 0.2                # the fix is this old when it comes (equinox_turn_memory.py)
GPS_MAX_AGE_S = 1.
GPS_MAX_ERROR_M = 10.
BEARING_SPEED_MIN = 2.
M_PER_DEG = 111320.
GAP_S = 0.5
OUTCOME_S = 8.
UNDO_S = equinox_auto_switch.UNDO_S      # gas so soon after this feature held the pedal down undoes it

# *** the pin in the HUD's 페달 상태 tile (equinoxPlan.equinoxBrakePlace) ***
HUD_NONE, HUD_SAVED, HUD_AHEAD, HUD_EASING = range(4)
HUD_SAVED_S = 1.5                # after the press, then the brake disc is back
HUD_MIN_S = 1.                   # three in four cues are under 0.5 s: shown as they are they would flicker


def _wrap(deg):
  return (deg + 180.) % 360. - 180.


def _cell_key(cell_la, cell_lo):
  return (cell_la.astype(np.int64) << 32) | cell_lo.astype(np.int64)


class Store:
  """The points of the earlier drives, looked up by place. What this drive adds counts from the next one."""

  def __init__(self, path=PLACES_PATH):
    self.path = path
    self.lock = threading.Lock()
    self.index = np.zeros(0, np.int64), np.zeros(0, POINT)      # both at once: the thread that loads sets it while the planner reads

  def load(self):
    if not self.path or not os.path.exists(self.path):
      return
    with self.lock:
      size = os.path.getsize(self.path)
      if size % POINT.itemsize:                         # the power went off while it was written
        with open(self.path, "r+b") as f:
          f.truncate(size - size % POINT.itemsize)
      points = np.fromfile(self.path, POINT)
      if len(points) > POINTS_MAX * 5 // 4:
        points = points[-POINTS_MAX:]
        tmp = self.path + ".tmp"
        points.tofile(tmp)
        os.replace(tmp, self.path)
    self.set(points)

  def set(self, points):
    points = points[(points["version"] == VERSION) & (points["h"] < 180) & ((points["brake"] <= BRAKE_MAX_M) | (points["brake"] == NO_BRAKE))]
    keys = _cell_key(points["la"] // CELL_LA, points["lo"] // CELL_LO)
    order = np.argsort(keys, kind="stable")
    self.index = keys[order], points[order]

  def near(self, la, lo):
    """The points of the cells around, la and lo in 1e-7 deg."""
    keys, points = self.index
    if not len(keys):
      return points[:0]
    rows, column = la // CELL_LA + np.arange(-1, 2), lo // CELL_LO
    a = np.searchsorted(keys, _cell_key(rows, np.full(3, column - 1)))
    b = np.searchsorted(keys, _cell_key(rows, np.full(3, column + 2)))
    return np.concatenate([points[i:j] for i, j in zip(a, b, strict=True)])

  def append(self, points):
    if self.path and len(points):
      with self.lock:
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        with open(self.path, "ab") as f:
          f.write(points.tobytes())


def _in_thread(job, *args):
  def run():
    try:
      job(*args)
    except Exception as e:
      print(f"equinox_brake_places: {type(e).__name__}: {e}")
  threading.Thread(target=run, daemon=True).start()


def append_log(line, path=LOG_PATH):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  if os.path.exists(path) and os.path.getsize(path) > LOG_MAX_BYTES:
    os.replace(path, path + ".1")
  with open(path, "a") as f:
    f.write(line + "\n")


class BrakePlaces:
  """One update per planner frame. later runs the file work: in a thread on the car, at once in tests."""

  def __init__(self, path=PLACES_PATH, log=append_log, later=_in_thread):
    self.store, self.log, self.later = Store(path), log, later
    self.t, self.when = None, 0
    self.saved = []                 # points settled, not written yet
    self.cue = self.other = None    # the cue going on, or waiting for what the driver does; and the same where it expected no brake
    self.gen = 0                    # equinox_auto_switch.py counts only the lines with its number
    self.hud, self.hud_until, self.braking = HUD_NONE, 0., False
    self._drop()

  def start(self):
    self.gen = equinox_auto_switch.generation("places", LOG_DIR)
    self.later(self.store.load)
    return self

  def _drop(self):
    """What it kept of the road behind is of no use after a gap."""
    self.d = 0.
    self.fix = None                 # (d, t, la [deg], lo [deg], heading [deg])
    self.fix_t = 0.
    self.heading = None
    self.open = deque()             # points still waiting for a brake: [d, la, lo, heading]
    self.point_d = self.look_d = -1e9
    self.eases = deque()            # where this feature held the pedal down: {start, end, v, low, gas}
    self.ahead = np.zeros(0)        # per earlier pass: metres from look_d to its brake, inf without one
    self.share = self.strength = 0.

  @property
  def passes(self):
    return len(self.ahead)

  def update(self, now, wall, mode, v_ego, brake, gas, gps, cue=False, eased=False, prob=0., ready=False):
    """gps: Gps or None. cue / eased / prob / ready: the engine braking of the frame before: the place's cue counted there, it held the pedal
    down because of the place, the chance of a brake, and whether a place would have counted."""
    if mode not in (LOG, ON):
      if self.t is not None:
        self.t = None
        self.hud = HUD_NONE
        self._drop()
      return
    dt = 0. if self.t is None else now - self.t
    if self.t is not None and not 0. <= dt < GAP_S:
      self._drop()
      dt = 0.
    self.t = now
    self.d += max(v_ego, 0.) * dt
    self._gps(now, v_ego, gps)
    saved = self._learn(now, wall, v_ego, brake, gas, eased)
    self._look(now, v_ego)
    self._show(now, brake, gas, cue, eased, saved)
    self.cue = self._follow(self.cue, now, wall, mode, v_ego, brake, gas, cue, eased, prob)
    unexpected = ready and not cue and self.cue is None and self.passes >= PASSES_MIN
    self.other = self._follow(self.other, now, wall, mode, v_ego, brake, gas, unexpected, False, prob, other=True)

  # *** where the car is ***

  def _gps(self, now, v_ego, g):
    if g is None or g.t == self.fix_t or not g.ok or not 0. < g.error <= GPS_MAX_ERROR_M or not 0. <= now - g.t <= GPS_MAX_AGE_S:
      return
    self.fix_t = g.t
    if g.speed >= BEARING_SPEED_MIN:
      self.heading = g.bearing % 360.
    if self.heading is not None:
      self.fix = (self.d - max(v_ego, 0.) * (GPS_DELAY_S + now - g.t), now, g.la, g.lo, self.heading)

  def _place(self, now):
    """(la, lo, heading) now, from the last fix and the way since; None without a fresh one."""
    if self.fix is None or now - self.fix[1] > GPS_MAX_AGE_S:
      return None
    d, _, la, lo, h = self.fix
    way, r = self.d - d, math.radians(h)
    return la + way * math.cos(r) / M_PER_DEG, lo + way * math.sin(r) / (M_PER_DEG * math.cos(math.radians(la))), h

  # *** this drive ***

  def _learn(self, now, wall, v_ego, brake, gas, eased):
    """True when the road behind was kept with a brake."""
    saved = False
    if self.when == 0 and wall > CLOCK_VALID:
      self.when = int(wall)
    if eased:
      if not self.eases or self.d - self.eases[-1]["end"] > POINT_M:
        self.eases.append({"start": self.d, "end": self.d, "v": v_ego, "low": v_ego, "gas": False})
      self.eases[-1]["end"] = self.d
    for e in self.eases:
      if self.d - e["start"] <= BRAKE_MAX_M:
        e["low"] = min(e["low"], v_ego)
        e["gas"] = e["gas"] or gas
    while self.eases and self.d - self.eases[0]["end"] > 2. * BRAKE_MAX_M:
      self.eases.popleft()

    if self.d - self.point_d >= POINT_M:
      place = self._place(now)
      if place is not None:
        self.point_d = self.d
        self.open.append((self.d, *place))
    if brake:
      while self.open:
        p = self.open.popleft()
        near = self.d - p[0] <= BRAKE_MAX_M
        self._settle(p, self.d - p[0] if near else None)
        saved = saved or (near and self.when > 0)
    while self.open and self.d - self.open[0][0] > BRAKE_MAX_M:
      eases = [e for e in self.eases if e["end"] >= self.open[0][0] and e["start"] <= self.open[0][0] + BRAKE_MAX_M]
      if any(self.d - e["start"] <= BRAKE_MAX_M for e in eases):
        break                                          # how that one ends is not known yet
      p = self.open.popleft()
      if not any(not e["gas"] and e["v"] - e["low"] >= SLOWED_MS for e in eases):
        self._settle(p, None)
    if len(self.saved) >= WRITE_POINTS or (self.saved and v_ego < 0.1):
      points, self.saved = np.array(self.saved, POINT), []
      self.later(self.store.append, points)
    return saved

  def _settle(self, p, metres):
    if self.when:
      _, la, lo, h = p
      self.saved.append((round(la * 1e7), round(lo * 1e7), self.when, int(h / 2.) % 180, NO_BRAKE if metres is None else round(metres), VERSION))

  # *** the drives before ***

  def _look(self, now, v_ego):
    if self.d - self.look_d >= LOOK_M:
      place = self._place(now)
      self.look_d = self.d
      self.ahead = np.zeros(0) if place is None else self._passes(*place)
    self.share = self.strength = 0.
    if len(self.ahead) >= PASSES_MIN:
      self.share = float(np.mean(self.ahead - (self.d - self.look_d) <= AHEAD_S * v_ego))
      self.strength = min(max((self.share - SHARE_RANGE[0]) / (SHARE_RANGE[1] - SHARE_RANGE[0]), 0.), 1.)

  def _passes(self, la, lo, h):
    q = self.store.near(int(la * 1e7), int(lo * 1e7))
    if not len(q):
      return np.zeros(0)
    y, x = (q["la"] * 1e-7 - la) * M_PER_DEG, (q["lo"] * 1e-7 - lo) * M_PER_DEG * math.cos(math.radians(la))
    off = y * y + x * x
    k = np.flatnonzero((off <= NEAR_M ** 2) & (np.abs(_wrap(q["h"] * 2. + 1. - h)) <= HEADING_DEG))
    if not len(k):
      return np.zeros(0)
    k = k[np.lexsort((off[k], q["when"][k]))]
    k = k[np.r_[True, np.diff(q["when"][k].astype(np.int64)) != 0]][-PASSES_MAX:]        # of every drive the nearest point
    r = math.radians(h)
    further = y[k] * math.cos(r) + x[k] * math.sin(r)                                      # that point lies this far ahead of the car
    return np.where(q["brake"][k] == NO_BRAKE, np.inf, q["brake"][k] + further)

  # *** the HUD ***

  def _show(self, now, brake, gas, cue, eased, saved):
    """The driver's brake or gas ends the pins of a cue at once, only the gas that of a saved brake."""
    held, pressed, self.braking = now < self.hud_until, brake and not self.braking, brake
    if saved and pressed:                              # once a press: a long brake goes on saving the road it covers
      self.hud, self.hud_until = HUD_SAVED, now + HUD_SAVED_S
    elif gas or not (held and self.hud == HUD_SAVED):
      if brake or gas:
        self.hud = HUD_NONE
      elif eased:
        if self.hud != HUD_EASING:
          self.hud, self.hud_until = HUD_EASING, now + HUD_MIN_S
      elif held and self.hud == HUD_EASING:
        pass
      elif cue:
        self.hud, self.hud_until = HUD_AHEAD, now + HUD_MIN_S      # runs on after it, so that short ones in a row are one pin
      elif not held:
        self.hud = HUD_NONE

  # *** the log: one line per cue ***

  def _follow(self, c, now, wall, mode, v_ego, brake, gas, cue, eased, prob, other=False):
    """The cue c a frame later, None when it is over. A stretch without one (other) is not made longer by going on: a road has many of them."""
    if c is None:
      if not cue or brake or gas:
        return None
      c = {"when": int(wall), "mode": mode, "kph": round(v_ego * 3.6, 1), "passes": self.passes,
           "share": 0., "p": 0., "held": False, "held_t": -1e9, "start": now, "last": now}
    if cue and not other:
      c["last"] = now
      c["share"], c["p"] = max(c["share"], self.share), max(c["p"], prob)
    if eased:
      c["held"], c["held_t"] = True, now
    end = "brake" if brake else "gas" if gas else "none" if now - c["last"] > OUTCOME_S else None
    if end is None:
      return c
    line = {"when": c["when"], "mode": c["mode"], "kph": c["kph"], "passes": c["passes"], "share": round(c["share"], 2), "p": round(c["p"], 2),
            "held": c["held"], "dur": round(c["last"] - c["start"], 2), "end": end, "after": round(now - c["start"], 1), "kph1": round(v_ego * 3.6, 1),
            "gen": self.gen}
    if other:
      line["other"] = True
    if c["held"]:
      line["undo"] = end == "gas" and now - c["held_t"] <= UNDO_S
    self.later(self.log, json.dumps(line, separators=(",", ":")))
    return None


class Gps(SimpleNamespace):
  """t: when it came, la, lo [deg], error: horizontal accuracy [m], ok: has a fix, speed [m/s], bearing [deg]"""


def read_gps(sm, service):
  if sm.recv_time[service] <= 0.:
    return None
  g = sm[service]
  return Gps(t=sm.recv_time[service], la=float(g.latitude), lo=float(g.longitude), error=float(g.horizontalAccuracy), ok=bool(g.hasFix),
             speed=float(g.speed), bearing=float(g.bearingDeg))
