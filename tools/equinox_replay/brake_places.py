#!/usr/bin/env python3
"""Where the driver brakes (frogpilot/controls/lib/equinox_brake_places.py), learned on this PC from the logged drives.

  python brake_places.py        every drive here, in order -> <cache>/brake_places/brake_places.bin, and what is in it

The file belongs in /data/log/equinox/ on the comma 3, which reads it when a drive starts: it then knows the roads driven so far instead of
starting from nothing. It holds places the driver goes to: never commit it. Nothing is written to the comma 3 here, and a file already there
has points of its own: put this one there only while there is none.

app.py shows on the map the brakes that were saved and the places they add up to, and the pin of the car's 페달 상태 tile (window()). A drive
whose log has the pin shows it as it was; for the others the car's code is run again, knowing only the drives before, set to log only.
"""
import hashlib
import importlib
import json
import os
import pickle
import time

import numpy as np

import carcode
import ingest
import turn_memory
from config import CACHE, local_rlogs
from drive import Drive, available

DIR = os.path.join(CACHE, "brake_places")
OUT = os.path.join(DIR, "brake_places.bin")
WINDOW = os.path.join(DIR, "window.json")
PLAN_DIR = os.path.join(DIR, "plan_v1")
DRIVE_DIR = os.path.join(DIR, "drives")
VERSION = 1                # raise it when the window's contents change
CODE = [carcode.LIB + "equinox_brake_places.py", carcode.LIB + "equinox_engine_brake.py"]
FRAME = 0.05               # s, the planner's
PLAN_AGE_S = 0.5
PROB_SINCE = 1798003080.   # 2026-12-23 14:18, commit 11fc73364: older logs have no chance of a brake in frogpilotPlan
SAME_PLACE_M, SAME_WAY_DEG = 25., 30.       # brakes this near to each other are one place on the map
SHOWN_BRAKES, SHOWN_SHARE = 2, 0.4          # a place is shown when so many drives braked there, and this share of all that passed


def module():
  carcode.load(carcode.NOW)
  return (importlib.import_module("openpilot.frogpilot.controls.lib." + n) for n in ("equinox_brake_places", "equinox_engine_brake"))


# *** what the other caches leave out: the chance of a brake, and the pin the car showed ***

def plan_path(seg):
  return os.path.join(PLAN_DIR, seg + ".npy")


def read_plan(item):
  import zstandard
  ingest.low_priority()
  seg, file = item
  log, out = ingest.schema(), []
  try:
    with open(file, "rb") as f:
      raw = zstandard.ZstdDecompressor().stream_reader(f).read()
    for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
      try:
        if e.which() == "frogpilotPlan":
          out.append((e.logMonoTime * 1e-9, e.frogpilotPlan.equinoxEbProb, e.frogpilotPlan.equinoxBrakePlace))
      except Exception:       # a message this schema does not know
        continue
  except Exception:           # the last segment of a drive can be cut off
    pass
  os.makedirs(PLAN_DIR, exist_ok=True)
  tmp = f"{plan_path(seg)}.{os.getpid()}.npy"
  np.save(tmp, np.array(out, float).reshape(-1, 3))
  os.replace(tmp, plan_path(seg))
  return seg


def _rows(paths, columns):
  rows = np.vstack([np.load(f) for f in paths if os.path.exists(f)] or [np.zeros((0, columns))])
  return rows[np.argsort(rows[:, 0], kind="stable")]


class Frames:
  """One drive as the planner saw it, frame by frame."""

  def __init__(self, bp, route, segments):
    d = Drive(route, segments)
    fixes = _rows([turn_memory.gps_path(f"{route}--{n}") for n in segments], 7)
    self.ok = bool(d.ok and d.wall and len(fixes))
    if not self.ok:
      return
    self.route, self.wall = route, d.wall
    k = np.arange(0, len(d.t), round(FRAME / ingest.DT))
    self.t, self.v, self.brake, self.gas = d.t[k], d["v"][k], d["brake"][k] > .5, d["gas"][k] > .5
    self.long, self.opening = d["long"][k] > .5, (d["lead"][k] > .5, d["lead_v"][k] - self.v)
    self.gap, self.accel = d["lead_d"][k], d["accel_cmd"][k]       # accel_cmd for the plan's aTarget, which the cache does not have
    self.fixes = [bp.Gps(t=t, la=la, lo=lo, error=error, ok=bool(ok), speed=speed, bearing=bearing) for t, la, lo, error, ok, speed, bearing in fixes.tolist()]
    self.fix = np.searchsorted(fixes[:, 0], self.t, side="right") - 1
    plan = _rows([plan_path(f"{route}--{n}") for n in segments], 3)
    i = np.searchsorted(plan[:, 0], self.t, side="right") - 1
    fresh = (i >= 0) & (self.t - plan[np.maximum(i, 0), 0] < PLAN_AGE_S) if len(plan) else np.zeros(len(k), bool)
    self.prob, self.pin = (np.where(fresh, plan[np.maximum(i, 0), c], 0.) if len(plan) else np.zeros(len(k)) for c in (1, 2))
    self.car = bool(self.pin.any())           # the car had the pin on this drive

  def run(self, bp, places, cue=None):
    """Drives places over it. cue: which frames may have one. Yields after every frame."""
    was = False
    for i, (now, v, brake, gas, f, prob, pin) in enumerate(zip(self.t.tolist(), self.v.tolist(), self.brake.tolist(), self.gas.tolist(), self.fix.tolist(),
                                                               self.prob.tolist(), self.pin.tolist(), strict=True)):
      places.update(now, self.wall + now, bp.LOG, v, brake, gas, self.fixes[f] if f >= 0 else None, cue=was, eased=pin == bp.HUD_EASING, prob=prob)
      yield i, now
      was = cue is not None and bool(cue[i]) and places.strength > START


START = 0.15               # equinox_engine_brake.START_STRENGTH, set by again()


def learn(item):
  """What one drive teaches: (route, when it began, its points, the brakes saved: [t, la, lo, heading])."""
  ingest.low_priority()
  bp, _ = module()
  route, segments = item
  frames = Frames(bp, route, segments)
  if not frames.ok:
    return route, 0., np.zeros(0, bp.POINT), []
  points, brakes, was = [], [], 0.
  places = bp.BrakePlaces(None, log=lambda line: None, later=lambda job, *args: job(*args))
  places.store.append = points.append
  for _, now in frames.run(bp, places):
    if places.hud == bp.HUD_SAVED and places.hud_until != was:
      la, lo, h = places._place(now) or (None, None, None)
      if la is not None:
        brakes.append([round(now, 2), round(la, 6), round(lo, 6), round(h)])
    was = places.hud_until if places.hud == bp.HUD_SAVED else 0.
  points.append(np.array(places.saved, bp.POINT))
  return route, frames.wall + frames.t[0], np.concatenate(points), brakes


def again(item):
  """The pin over one drive: (route, whether the car itself showed it, [from, to, state] in the log's time)."""
  global START
  ingest.low_priority()
  bp, eb = module()
  START = eb.START_STRENGTH
  route, segments, before = item
  frames = Frames(bp, route, segments)
  if not frames.ok:
    return route, False, []
  pin = frames.pin
  if not frames.car:
    lead, rel = frames.opening
    ahead = zip(lead.tolist(), frames.gap.tolist(), strict=True)
    least = np.array([eb.place_prob(*q) for q in zip(frames.v.tolist(), frames.accel.tolist(), ahead, strict=True)])
    cue = frames.long & ~frames.brake & ~frames.gas & (frames.v >= eb.MIN_SPEED_MS) & ~(lead & (rel > eb.LEAD_OPENING_MS)) & (frames.prob >= least)
    places, pin = bp.BrakePlaces(None, log=lambda line: None, later=lambda job, *args: job(*args)), np.zeros(len(frames.t))
    places.store.set(before)
    places.store.append = lambda points: None
    for i, _ in frames.run(bp, places, cue):
      pin[i] = places.hud
  edge = np.flatnonzero(np.diff(np.r_[0., pin, 0.]))
  cuts = np.unique(np.r_[0, edge, len(pin)])
  return route, frames.car, [[round(float(frames.t[a]), 2), round(float(frames.t[b - 1]) + FRAME, 2), int(pin[a])] for a, b in zip(cuts[:-1], cuts[1:], strict=True) if pin[a]]


def on_map(points, brakes):
  """The places the brakes of all drives add up to. brakes: [when the drive began, la, lo, heading]"""
  bp, _ = module()
  bp.PASSES_MAX = 10**6                     # here all of them count
  look = bp.BrakePlaces(None)
  look.store.set(points)
  found = []                                # la, lo, heading, the drives that braked
  centres = np.zeros((len(brakes), 3))
  for when, la, lo, h in sorted(brakes):
    c, k = centres[:len(found)], None
    if len(c):
      far = np.hypot((c[:, 0] - la) * bp.M_PER_DEG, (c[:, 1] - lo) * bp.M_PER_DEG * np.cos(np.radians(la)))
      far[np.abs((c[:, 2] - h + 180.) % 360. - 180.) > SAME_WAY_DEG] = np.inf
      k = int(far.argmin()) if far.min() <= SAME_PLACE_M else None
    if k is None:
      centres[len(found)] = la, lo, h
      found.append([[la, lo], {when}, 1])
    else:
      (a, b), drives, n = found[k]
      found[k] = [[(a * n + la) / (n + 1), (b * n + lo) / (n + 1)], drives | {when}, n + 1]
      centres[k, :2] = found[k][0]
  out = []
  for (la, lo), h, drives in ((q[0], c[2], q[1]) for q, c in zip(found, centres, strict=False)):
    if len(drives) < SHOWN_BRAKES:
      continue
    passes = max(len(look._passes(la, lo, h)), len(drives))
    if len(drives) >= SHOWN_SHARE * passes:
      out.append({"la": round(la, 6), "lo": round(lo, 6), "h": round(h), "braked": len(drives), "passes": passes})
  return out


def _missing():
  """[(reader, [segment, log])] not read yet."""
  logs, gps, plan = local_rlogs(), [], []
  for route, segments in available().items():
    names = [f"{route}--{n}" for n in segments if f"{route}--{n}" in logs]
    gps += [(n, logs[n]) for n in names if not os.path.exists(turn_memory.gps_path(n))]
    new = [(n, logs[n]) for n in names if not os.path.exists(plan_path(n))]
    if new:
      d = Drive(route, segments[-1:])
      plan += new if d.ok and (d.start is None or d.start >= PROB_SINCE) else []
  return [(turn_memory.read_gps, gps), (read_plan, plan)]


def _key(*what):
  """What a result is good for: these drives, with the car's code as it is."""
  h = hashlib.sha1(json.dumps([VERSION, *what]).encode())
  for name in CODE:
    with open(os.path.join(carcode.REPO, name), "rb") as f:
      h.update(f.read().replace(b"\r\n", b"\n"))
  return h.hexdigest()


def _kept(job):
  """learn() or again(), or what it gave before. job: (which, its key, its item). One file each per drive, so that they do not pile up."""
  work, key, item = job
  path = os.path.join(DRIVE_DIR, f"{item[0]}.{work.__name__}.pkl")
  try:
    with open(path, "rb") as f:
      had, out = pickle.load(f)
    if had == key:
      return out
  except (OSError, ValueError, EOFError, pickle.UnpicklingError):
    pass
  if work is again:
    item = *item[:2], np.load(item[2], mmap_mode="r")[:item[3]]
  out = work(item)
  os.makedirs(DRIVE_DIR, exist_ok=True)
  tmp = f"{path}.{os.getpid()}"
  with open(tmp, "wb") as f:
    pickle.dump((key, out), f)
  os.replace(tmp, path)
  return out


def learn_all(p):
  jobs = [(learn, _key(q), q) for q in sorted(available().items(), key=lambda q: -len(q[1]))]
  return sorted(p.imap_unordered(_kept, jobs, chunksize=1), key=lambda q: q[1])


def last():
  """The window as it was left, or None."""
  try:
    with open(WINDOW, encoding="utf8") as f:
      had = json.load(f)
    return had if {"key", "drives", "places"} <= had.keys() else None
  except (OSError, ValueError, AttributeError):
    return None


def window(progress=lambda step, done, total: None):
  """{"drives": {route: {"car", "brakes": [t, la, lo], "pins": [from, to, state]}}, "places": [...]}. Kept until a drive or the car's code is new."""
  key = _key(sorted(available().items()))
  had = last()
  if had and had["key"] == key:
    return had
  segments = available()
  with turn_memory.Pool(turn_memory.PROCESSES) as p:
    for reader, jobs in _missing():
      for i, _ in enumerate(p.imap_unordered(reader, jobs, chunksize=2), 1):
        progress("브레이크 위치 읽기", i, len(jobs))
    progress("브레이크 위치 배우기", 0, 0)
    drives = learn_all(p)
    known = [q for q in drives if q[1]]
    everything = np.concatenate([q[2] for q in known]) if known else np.zeros(0)
    os.makedirs(DIR, exist_ok=True)
    file = os.path.join(DIR, "learned.npy")               # one file for all: a drive takes the points of those before it
    np.save(file, everything)
    ends = np.cumsum([0, *(len(q[2]) for q in known)]).tolist()
    jobs = [(again, _key([(x[0], segments[x[0]]) for x in known[:i + 1]]), (q[0], segments[q[0]], file, ends[i])) for i, q in enumerate(known)]
    out = {}
    for i, (route, car, pins) in enumerate(p.imap_unordered(_kept, jobs, chunksize=1), 1):
      out[route] = {"car": car, "pins": pins}
      progress("브레이크 위치 확인", i, len(jobs))
    for q in known:
      out[q[0]]["brakes"] = [b[:3] for b in q[3]]
    places = p.apply(on_map, (everything, [[q[1], *b[1:]] for q in known for b in q[3]])) if known else []
  data = {"key": key, "drives": out, "places": places}
  with open(WINDOW + ".tmp", "w", encoding="utf8") as f:
    json.dump(data, f, separators=(",", ":"))
  os.replace(WINDOW + ".tmp", WINDOW)
  return data


def main():
  start = time.time()
  with turn_memory.Pool(turn_memory.PROCESSES) as p:
    p.map(turn_memory.read_gps, _missing()[0][1], chunksize=2)
    drives = learn_all(p)
  points = np.concatenate([q[2] for q in drives])
  os.makedirs(DIR, exist_ok=True)
  tmp = OUT + ".tmp"
  points.tofile(tmp)
  os.replace(tmp, OUT)
  print(f"주행 {sum(len(q[2]) > 0 for q in drives)}개, {len(points) / 100:.0f} km, {points.nbytes / 1e6:.1f} MB, {time.time() - start:.0f}초 -> {OUT}")


if __name__ == "__main__":
  main()
