"""Equinox custom: remembers the speed cameras the phone told of, for when the phone tells nothing.

docs/equinox/camera_memory_design.md. On 2026-12-31 the phone resent one old packet for 6.4 km, and four cameras the car had passed on earlier
drives went by without a word. This keeps, for every camera passed, its limit and the way in: the car's own track over the last TRAIL_M, in
metres before the camera. A camera counts as ahead only while the car is on that track, going the same way, so one for the other direction or
beyond a turn the car did not take is left alone. Two roads on top of each other cannot be told apart.

It is a spare only. While the phone's camera data works, the phone alone counts. When it does not (no link, one packet again and again, or its
TMAP part silent, silent() below), equinox_nda puts the remembered camera into equinoxNavi's camera fields, with camFromMemory, and the
slowdown and the sign work as with the phone's own.

With EquinoxCameraMemory Log it learns and writes down whether the phone, while it works, shows the same camera there; with On it is used,
with Off nothing. Auto (the default) goes from Log to On and back by itself, by what the log says (equinox_auto_switch.py). The comparison
goes on while it is On, as it needs only the phone to work.

Left out: sections (구간단속), which need the length driven inside, speed bumps, and everything without a limit.

Files in /data/log/equinox (the first holds places the driver goes to: it stays on the device):

  camera_memory_places.jsonl  every pass it learned from, and the cameras it was told to forget
  camera_memory.jsonl         what happened, without coordinates: "camera" (compared with the phone), "used", "forgot"

It runs as a thread of equinox_nda, like equinox_turn_memory.py and for the same reason. If it stops, no camera comes from it.
"""
import json
import math
import os
import time
from collections import deque
from types import SimpleNamespace

import numpy as np

from openpilot.frogpilot.selfdrive.controls.lib.equinox_auto_switch import effective, generation
from openpilot.frogpilot.selfdrive.controls.lib.equinox_navi_link import EquinoxNaviCameras, INCIDENT_TYPE_MIN

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
PLACES_PATH = os.path.join(LOG_DIR, "camera_memory_places.jsonl")
LOG_PATH = os.path.join(LOG_DIR, "camera_memory.jsonl")
LOG_MAX_BYTES = 512 * 1024
LINES_MAX = 1500
VERSION = 1

OFF, LOG, ON, AUTO = 0, 1, 2, 3    # EquinoxCameraMemory. CameraMemory.mode is never AUTO (read_mode)

# *** what the phone shows ***
NOT_KEPT = (2, 3, 4, 22)           # section start, end, inside; speed bump
LIMIT_MIN, LIMIT_MAX = 20, 120     # equinox_speed_limiter.MIN_LIMIT, MAX_LIMIT
LINK_TIMEOUT_S = 6.                # equinox_nda empties the camera fields after this
SEEN_LAST_M = 70.                  # its distance came down to this: the car came to the camera (254 of 316, 12-20..31; the others turned off)
SAME_M = 50.                       # reports whose place is this close together are of one camera

# *** the way in ***
TRAIL_M, TRAIL_STEP_M = 800., 40.
TRAIL_MIN_M = 120.                 # a shorter one is of no use
GPS_HOLE_M = 120.                  # further between two fixes (a tunnel): the track before it is not kept
TURNED_DEG = 35.                   # turned so much between the phone's last word and the camera's place: not passed
PASSES_KEPT = 3                    # of one camera, the newest: they may come from different roads

# *** is the car on it ***
ASIDE_M, HEADING_DEG = 18., 25.
USE_M = 600.                       # the phone itself shows a camera from 520 m (median)
ON_TRACK_M = 60.                   # driven on the track before it counts
NEAR_LA, NEAR_LO = .0085, .0105    # [deg], over 900 m: further cameras are not looked at

# *** compared with the phone ***
JUDGE_M = 300.                     # judged only if the car came this close on the track
PHONE_M = 400.                     # and the phone worked all the way from here (or from where it was first ahead)
MISSED_MAX = 2                     # so often in a row the phone, working, did not show it: the camera is gone

# *** GPS ***
GPS_DELAY_S = .2                   # as equinox_turn_memory.py
GPS_MAX_AGE_S = 1.
GPS_MAX_ERROR_M = 8.
BEARING_SPEED_MIN = 2.
M_PER_DEG = 111320.
FIX_STEP_M = 5.
GAP_S = 1.


def _wrap(deg):
  return (deg + 180.) % 360. - 180.


def kept(cam_type, limit, dist):
  """Whether this is a camera the slowdown would act on and this remembers."""
  return dist > 0 and LIMIT_MIN <= limit <= LIMIT_MAX and cam_type not in NOT_KEPT and 0 <= cam_type < INCIDENT_TYPE_MIN


class Pass:
  """One pass at a camera: trail is [[metres before it, la, lo, heading], ...], the camera's own place first."""

  def __init__(self, trail):
    self.trail = np.array(trail, float)
    if self.trail.ndim != 2 or self.trail.shape[1] != 4 or len(self.trail) < 2 or not np.isfinite(self.trail).all():
      raise ValueError("trail")
    self.cos = math.cos(math.radians(self.trail[0, 1]))

  def left(self, la, lo, h):
    """Metres to the camera along the track, or None: the car is not on it."""
    t = self.trail
    north, east = (la - t[:, 1]) * M_PER_DEG, (lo - t[:, 2]) * M_PER_DEG * self.cos
    i = int(np.argmin(north * north + east * east))
    r = math.radians(t[i, 3])
    ahead = north[i] * math.cos(r) + east[i] * math.sin(r)
    aside = -north[i] * math.sin(r) + east[i] * math.cos(r)
    if abs(aside) > ASIDE_M or abs(ahead) > TRAIL_STEP_M or abs(_wrap(h - t[i, 3])) > HEADING_DEG:
      return None
    return float(t[i, 0] - ahead)


class Camera:
  def __init__(self, q):
    self.passes = []
    self.missed = 0
    self.add(q)

  def add(self, q):
    self.passes = (self.passes + [Pass(q["trail"])])[-PASSES_KEPT:]
    self.lines = (getattr(self, "lines", []) + [q])[-PASSES_KEPT:]
    self.type, self.limit = int(q["type"]), int(q["limit"])        # the newest: a limit can change
    self.la, self.lo, self.h = (float(x) for x in self.passes[-1].trail[0, 1:])

  def near(self, la, lo):
    return abs(la - self.la) < NEAR_LA and abs(lo - self.lo) < NEAR_LO

  def is_at(self, la, lo, h):
    r = math.radians(self.la)
    return math.hypot((la - self.la) * M_PER_DEG, (lo - self.lo) * M_PER_DEG * math.cos(r)) < SAME_M and abs(_wrap(h - self.h)) < TURNED_DEG

  def left(self, la, lo, h):
    some = [x for x in (p.left(la, lo, h) for p in self.passes) if x is not None]
    return min(some, key=abs) if some else None


class Memory:
  def __init__(self, path=PLACES_PATH):
    self.path, self.cameras = path, []

  def load(self):
    if not self.path or not os.path.exists(self.path):
      return
    with open(self.path, encoding="utf8", errors="replace") as f:
      text = f.read()
    if text and not text.endswith("\n"):               # the power went off while a line was written: the next one starts its own
      with open(self.path, "a") as f:
        f.write("\n")
    lines = text.splitlines()
    self.set(lines)
    if len(lines) > LINES_MAX:
      tmp = self.path + ".tmp"
      with open(tmp, "w") as f:
        f.write("".join(json.dumps(q, separators=(",", ":")) + "\n" for c in self.cameras[-LINES_MAX // (2 * PASSES_KEPT):] for q in c.lines))
        f.flush()
        os.fsync(f.fileno())
      os.replace(tmp, self.path)

  def set(self, lines):
    self.cameras = []
    for line in lines:
      try:
        q = json.loads(line)
        if q["v"] == VERSION:
          self._file(q)
      except (ValueError, KeyError, TypeError, IndexError):
        continue

  def find(self, la, lo, h):
    at = [c for c in self.cameras if c.near(la, lo) and c.is_at(la, lo, h)]
    return min(at, key=lambda c: abs(la - c.la) + abs(lo - c.lo)) if at else None

  def _file(self, q):
    _, la, lo, h = q["trail"][0]
    c = self.find(la, lo, h)
    if q.get("forget"):
      if c is not None:
        self.cameras.remove(c)
      return
    if not kept(int(q["type"]), int(q["limit"]), 1):
      raise ValueError("limit")
    if c is None:
      self.cameras.append(Camera(q))
    else:
      c.add(q)

  def add(self, q):
    self._file(q)
    if self.path:
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      with open(self.path, "a") as f:
        f.write(json.dumps(q, separators=(",", ":")) + "\n")


class CameraMemory:
  """Fed one sample per equinoxNavi message (read_sample)."""

  def __init__(self, path=PLACES_PATH, log=None, mode=LOG):
    self.memory, self.log, self.mode = Memory(path), log or (lambda line: None), mode
    self.gen = 0                     # equinox_auto_switch.py counts only the lines with its number
    self.t = None
    self._drop()

  def _drop(self):
    """A new drive, or a gap: what it kept of the road behind is of no use."""
    self.d = 0.
    self.fixes = deque()             # (d, la, lo, bearing), FIX_STEP_M apart
    self.fix_t = 0.
    self.last = None                 # the newest fix, whatever its distance from the one before
    self.link = EquinoxNaviCameras()
    self.worked_d = None             # the phone's camera data has worked since here
    self.shown = []                  # cameras the phone shows: {type, limit, at, near}
    self.ahead = {}                  # id(camera): {camera, from_d, left, lost_d, closest, phone: limit the phone showed there}
    self.stop()

  def stop(self):
    self.out = None                  # (type, limit, metres): what equinox_nda shows when the phone is silent and the mode is On

  # *** the phone ***

  def silent(self, s):
    """The phone's camera data is not there: no link, one old packet again and again, or TMAP gives nothing."""
    linked = 0. <= s.age < LINK_TIMEOUT_S
    cam, sec, bump = (0, 0, 0) if s.from_memory else (s.cam_type, s.sec_dist, s.bump_dist)
    self.link.update(s.t, linked, s.v, cam, sec, bump, s.road_limit, s.frozen)
    return not linked or s.frozen or self.link.told and not self.link.works

  def _phone(self, s, silent):
    if silent or not self.link.works:
      self.worked_d = None
    elif self.worked_d is None:
      self.worked_d = self.d
    if not silent and not s.from_memory and kept(s.cam_type, s.cam_limit, s.cam_dist):
      at = self.d + s.cam_dist
      c = next((c for c in self.shown if abs(c["at"] - at) < SAME_M and c["limit"] == s.cam_limit), None)
      if c is None:
        c = {"type": s.cam_type, "limit": s.cam_limit, "at": at, "near": s.cam_dist}
        self.shown.append(c)
      c.update(type=s.cam_type, at=at, near=min(c["near"], s.cam_dist), h=self.last[3] if self.last else None)
    for c in list(self.shown):
      # a little past it, so that a fix from beyond its place is there, too
      if self.d >= c["at"] + 10. and self.last is not None and self.last[0] >= c["at"]:
        self.shown.remove(c)
        if c["near"] <= SEEN_LAST_M:
          self._learn(s, c)
      elif self.d > c["at"] + 100.:
        self.shown.remove(c)

  # *** learning ***

  def _trail(self, at):
    """The car's track back from `at`, or None."""
    f = [self.fixes[-1]]
    for q in list(self.fixes)[-2::-1]:
      if f[-1][0] - q[0] > GPS_HOLE_M:
        break
      f.append(q)
    f = np.array(f[::-1])
    reach = min(TRAIL_M, at - f[0, 0])
    if reach < TRAIL_MIN_M or f[-1, 0] < at:
      return None
    back = np.arange(0., reach + .1, TRAIL_STEP_M)
    d = at - back
    la, lo = np.interp(d, f[:, 0], f[:, 1]), np.interp(d, f[:, 0], f[:, 2])
    h = f[np.abs(f[:, 0][None] - d[:, None]).argmin(1), 3]
    return [[int(b), round(float(a), 6), round(float(o), 6), round(float(x), 1)] for b, a, o, x in zip(back, la, lo, h, strict=True)]

  def _learn(self, s, c):
    trail = self._trail(c["at"]) if self.fixes else None
    if trail is None or c["h"] is None or abs(_wrap(trail[0][3] - c["h"])) > TURNED_DEG:
      return
    known = self.memory.find(*trail[0][1:])
    if known is not None and known.limit == c["limit"]:
      known.missed = 0
      if known.left(*trail[-1][1:]) is not None:
        return                       # nothing new: the same camera by the same way
    self.memory.add({"v": VERSION, "when": s.when, "type": c["type"], "limit": c["limit"], "trail": trail})

  # *** where the car is ***

  def _fix(self, s):
    g = s.gps
    if g is None or g.t == self.fix_t or not g.ok or not 0. < g.error <= GPS_MAX_ERROR_M or s.t - g.t > GPS_MAX_AGE_S or g.speed < BEARING_SPEED_MIN:
      return
    self.fix_t = g.t
    self.last = (self.d - s.v * (GPS_DELAY_S + s.t - g.t), g.la, g.lo, g.bearing)
    if not self.fixes or self.last[0] - self.fixes[-1][0] >= FIX_STEP_M:
      self.fixes.append(self.last)
    while self.d - self.fixes[0][0] > TRAIL_M + 200.:
      self.fixes.popleft()

  def _place(self):
    """The newest fix, moved on by the wheels; None when it is too old for that."""
    if self.last is None or self.d - self.last[0] > 30.:
      return None
    d, la, lo, h = self.last
    on, r = self.d - d, math.radians(h)
    return la + on * math.cos(r) / M_PER_DEG, lo + on * math.sin(r) / (M_PER_DEG * math.cos(math.radians(la))), h

  # *** the cameras ahead ***

  def _look(self, s, silent):
    self.stop()
    place = self._place()
    for c in self.memory.cameras if place is not None else []:
      left = c.left(*place) if c.near(place[0], place[1]) else None
      if left is not None and 0. < left <= USE_M:
        a = self.ahead.setdefault(id(c), {"camera": c, "from_d": self.d, "phone": None, "err": None, "used": False, "gas": False, "cap": False, "worked": True})
        a.update(left=left, at=self.d + left, seen_d=self.d)
    best = None
    for key, a in list(self.ahead.items()):
      left = a["at"] - self.d
      a["worked"] &= self.worked_d is not None or left > PHONE_M
      for p in self.shown:
        if abs(p["at"] - a["at"]) < SAME_M and p["near"] < USE_M:
          a["phone"], a["err"] = p["limit"], round(a["at"] - p["at"], 1)
      if left <= 0. or self.d - a["seen_d"] > ON_TRACK_M:
        del self.ahead[key]
        self._done(s, a, passed=left <= 0.)
      elif silent and self.d - a["from_d"] >= ON_TRACK_M and (best is None or left < best["at"] - self.d):
        best = a
    if best is not None and self.mode == ON:
      self.out = best["camera"].type, best["camera"].limit, max(1, int(round(best["at"] - self.d)))
      best["used"] = True
      best["gas"] |= s.gas

  def _done(self, s, a, passed):
    """The camera is behind, or the car left the way to it."""
    c, left = a["camera"], a["at"] - self.d
    if a["used"]:
      self._write(s, "used", limit=c.limit, passed=passed, gas=a["gas"], kph=round(s.v * 3.6))
    if not a["worked"] or self.worked_d is None or a["left"] > JUDGE_M or a["seen_d"] - a["from_d"] < ON_TRACK_M:
      return
    self._write(s, "camera", limit=c.limit, phone=a["phone"], err=a["err"], passed=passed, left=round(left), far=round(a["at"] - a["from_d"]),
                type=c.type)
    if passed and a["phone"] is None:
      c.missed += 1
      if c.missed >= MISSED_MAX and c in self.memory.cameras:
        self.memory.add({"v": VERSION, "when": s.when, "trail": c.lines[-1]["trail"][:1], "forget": "not shown"})
        self._write(s, "forgot", limit=c.limit, type=c.type)
    elif a["phone"] is not None:
      c.missed = 0

  def update(self, s):
    dt = 0. if self.t is None else s.t - self.t
    if self.t is not None and not 0. <= dt < GAP_S:
      self._drop()
      dt = 0.
    self.t = s.t
    self.d += max(0., s.v) * dt
    self._fix(s)
    silent = self.silent(s)
    self._look(s, silent)            # before learning: a camera must not be compared with what was learned from this pass
    self._phone(s, silent)

  def _write(self, s, event, **kw):
    self.log(json.dumps({"t": round(s.t, 2), "when": s.when, "event": event, **kw, "mode": self.mode, "gen": self.gen}, separators=(",", ":")))


def read_sample(sm, now, gps_service, wall):
  """What CameraMemory reads, from the messages."""
  cs, navi, g = sm["carState"], sm["equinoxNavi"], sm[gps_service]
  gps = SimpleNamespace(t=sm.recv_time[gps_service], la=float(g.latitude), lo=float(g.longitude), error=float(g.horizontalAccuracy),
                        ok=bool(g.hasFix), speed=float(g.speed), bearing=float(g.bearingDeg)) if sm.recv_time[gps_service] > 0. else None
  return SimpleNamespace(
    t=now, when=int(wall), v=float(cs.vEgo), gas=bool(cs.gasPressed), gps=gps, cam_type=int(navi.camType), cam_limit=int(navi.camLimitSpeed),
    cam_dist=int(navi.camLimitSpeedLeftDist), sec_dist=int(navi.sectionLeftDist), bump_dist=int(navi.bumpLeftDist), road_limit=int(navi.phoneRoadLimit),
    age=float(navi.lastPacketAgeS), frozen=bool(navi.phoneFrozen), from_memory=bool(navi.camFromMemory))


# *** on the car: a thread of equinox_nda ***

ERRORS_MAX = 5
MODE_EVERY_S = 2.
STATE_MAX_AGE_S = .5
_state = None, -1e9                # (CameraMemory.out, when this was so): from the thread to equinox_nda's loop


def state(now):
  """(type, limit, metres) of the remembered camera ahead, or None. None once the thread is late or gone."""
  out, t = _state
  return out if 0. <= now - t < STATE_MAX_AGE_S else None


def read_mode(params):
  try:
    v = params.get("EquinoxCameraMemory", return_default=True)
    v = LOG if v is None or str(v) == "" else int(v)
    if v == AUTO:
      return effective("cameras", v, LOG_DIR)
    return v if v in (OFF, LOG, ON) else LOG
  except Exception:                # a key this build does not know, or no number
    return LOG


def append_log(line, path=LOG_PATH):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  if os.path.exists(path) and os.path.getsize(path) > LOG_MAX_BYTES:
    os.replace(path, path + ".1")
  with open(path, "a") as f:
    f.write(line + "\n")


def record(sm, gps_service, cameras, params=None, frames=None):
  """Feeds the messages to `cameras` until it has failed ERRORS_MAX times. frames: stop after so many updates (tests)."""
  global _state
  errors, mode_t = 0, -1e9
  while errors < ERRORS_MAX and (frames is None or frames > 0):
    frames = None if frames is None else frames - 1
    try:
      sm.update(1000)
      now = time.monotonic()
      if params is not None and now - mode_t > MODE_EVERY_S:
        mode_t, cameras.mode, cameras.gen = now, read_mode(params), generation("cameras", LOG_DIR)    # they change with the ignition off only
      if cameras.mode == OFF:
        _state = None, now
        cameras.stop()
      elif sm.updated["equinoxNavi"] and now - sm.recv_time["carState"] < GAP_S and sm.recv_time["carState"] > 0.:
        cameras.update(read_sample(sm, now, gps_service, time.time()))
        _state = cameras.out, now
    except Exception as e:
      errors += 1
      _state = None, -1e9
      cameras.stop()
      print(f"equinox_camera_memory: {type(e).__name__}: {e}" + (", stopped" if errors >= ERRORS_MAX else ""))
      time.sleep(.1)
  _state = None, -1e9
  return errors


def recorder():
  """The thread. Whatever goes wrong ends the memory and nothing else."""
  try:
    import openpilot.cereal.messaging as messaging
    from openpilot.common.gps import get_gps_location_service
    from openpilot.common.params import Params

    params = Params()
    gps_service = get_gps_location_service(params)
    cameras = CameraMemory(log=append_log)
    cameras.memory.load()
    record(messaging.SubMaster(["equinoxNavi", "carState", gps_service], poll="equinoxNavi"), gps_service, cameras, params)
  except Exception as e:
    print(f"equinox_camera_memory: off: {type(e).__name__}: {e}")
