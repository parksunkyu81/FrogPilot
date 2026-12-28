#!/usr/bin/env python3
"""The remembered lane changes (frogpilot/controls/lib/equinox_lane_memory.py, record only) on this PC.

  python lane_memory.py                   run the code over every drive here, oldest first, from an empty memory
  python lane_memory.py --log FILE        sum up a lane_memory.jsonl that the car wrote

The first one also writes what it learned to <cache>/lane_memory/lane_memory_visits.jsonl: copied to /data/log/equinox/ on the
comma 3 it gives the car the places of the past drives. It holds places the driver goes to: never commit it.
"""
import collections
import json
import os
import sys
import time
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import carcode
import ingest
from atc_inputs import CAR, MODEL, NAV, STATE, Inputs
from config import CACHE, local_rlogs
from drive import Drive, available

DIR = os.path.join(CACHE, "lane_memory")
C, N, S, M = ({k: i for i, k in enumerate(x)} for x in (CAR, NAV, STATE, MODEL))


# *** GPS with its accuracy, which the other caches leave out ***

def gps_path(seg):
  return os.path.join(DIR, "gps_v2", seg + ".npy")


def read_gps(item):
  import zstandard
  ingest.low_priority()
  seg, file = item
  log, out = ingest.schema(), []
  try:
    with open(file, "rb") as f:
      raw = zstandard.ZstdDecompressor().stream_reader(f).read()
    for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
      try:
        if e.which() == "gpsLocationExternal":
          q = e.gpsLocationExternal
          out.append((e.logMonoTime * 1e-9, q.latitude, q.longitude, q.horizontalAccuracy, q.hasFix, q.speed, q.bearingDeg))
      except Exception:       # a message this schema does not know
        continue
  except Exception:           # the last segment of a drive can be cut off
    pass
  np.save(gps_path(seg), np.array(out, float).reshape(-1, 7))
  return seg


class _Line:
  __slots__ = ("y",)

  def __init__(self, y):
    self.y = y


def samples(route, segments):
  """One sample per modelV2, as equinox_lane_memory.read_sample gives it on the car."""
  x, d = Inputs(route, segments), Drive(route, segments)
  if not x.ok or not d.ok or not len(x.nav_t):
    return
  files = [gps_path(f"{route}--{n}") for n in segments]
  gps = np.vstack([np.load(f) for f in files if os.path.exists(f)] or [np.zeros((0, 7))])
  gps = gps[np.argsort(gps[:, 0])]
  last = lambda t: np.searchsorted(t, x.model_t, side="right") - 1
  car, nav, fix, cur = np.maximum(last(x.car_t), 0), last(x.nav_t), last(gps[:, 0]), np.maximum(last(d.t), 0)
  curvature = d["c"]
  for i, t in enumerate(x.model_t):
    c, g, p, q = x.car[car[i]], x.geometry[i], x.probs[i], x.state[i]
    n = x.nav[nav[i]] if nav[i] >= 0 and t - x.nav_t[nav[i]] < .5 else None
    f = gps[fix[i]] if fix[i] >= 0 else None
    yield SimpleNamespace(
      t=float(t), when=int((d.wall or 0) + t), v=float(c[C["v"]]), curvature=float(curvature[cur[i]]), left=bool(c[C["lb"]]), right=bool(c[C["rb"]]),
      left_bsm=bool(c[C["lbs"]]), right_bsm=bool(c[C["rbs"]]), pressed=bool(c[C["pressed"]]), lat_active=bool(q[S["lat"]]),
      lane_change=int(x.model[i, M["lc_state"]]), lines=[_Line(g[33 * k:33 * k + 33]) for k in range(4)], probs=[float(a) for a in p[:4]],
      edges=[_Line(g[33 * k:33 * k + 33]) for k in (4, 5)], atc_type=x.atc_type[nav[i]] if n is not None else "",
      info=int(n[N["info"]]) if n is not None else 0, dist=float(n[N["dist"]]) if n is not None else 0.,
      gps=None if f is None else SimpleNamespace(t=float(f[0]), la=float(f[1]), lo=float(f[2]), error=float(f[3]), ok=bool(f[4]), speed=float(f[5]), bearing=float(f[6])))


def replay(visits_path=None):
  """[(route, event)] of all drives in order; the memory goes on from one to the next."""
  carcode.load(os.getenv("EQUINOX_LANE_MEMORY_CODE", carcode.NOW))
  import importlib
  code = importlib.import_module("openpilot.frogpilot.controls.lib.equinox_lane_memory")
  out, busy, frames, worst = [], 0., 0, 0.
  memory = code.Memory(visits_path)
  for route, segments in sorted(available().items()):
    lane = code.LaneMemory(visits_path, log=lambda line, r=route: out.append((r, json.loads(line))))
    lane.memory = memory
    for s in samples(route, segments):
      start = time.perf_counter()
      lane.update(s)
      took = time.perf_counter() - start
      busy, worst = busy + took, max(worst, took)
      frames += 1
  return out, busy / max(frames, 1), frames, worst


def summary(events):
  """{side: counts} of what it would have done."""
  out = {}
  for side in ("left", "right"):
    e = [q for q in events if q.get("side") == side]
    turns = [q for q in e if q["event"] == "turn"]
    c = collections.Counter(w["is"] for q in turns for w in q["woulds"])
    c["changes_without"] = sum(1 for q in turns if q["changed"] and not q["woulds"])
    c["passes"] = sum(1 for q in e if q["event"] == "pass")
    out[side] = dict(c)
  return out


def show(events):
  names = {"right": "맞음", "early": "너무 이름", "late": "늦음", "wrong": "틀림", "unknown": "판정 불가", "changes_without": "기억 없이 옮긴 회전", "passes": "기억한 자리를 지났지만 시작 안 함"}
  for side, c in summary(events).items():
    print({"left": "좌회전", "right": "우회전"}[side] + ":", ", ".join(f"{names[k]} {c.get(k, 0)}" for k in names))


def main():
  if "--log" in sys.argv:
    with open(sys.argv[sys.argv.index("--log") + 1], encoding="utf8") as f:
      show([json.loads(line) for line in f if line.endswith("}\n")])
    return
  os.makedirs(os.path.join(DIR, "gps_v2"), exist_ok=True)
  logs = local_rlogs()
  todo = [(f"{r}--{n}", logs[f"{r}--{n}"]) for r, s in available().items() for n in s if f"{r}--{n}" in logs and not os.path.exists(gps_path(f"{r}--{n}"))]
  if todo:
    print(len(todo), "segments without GPS here: reading them", flush=True)
    with Pool(5) as pool:
      for _ in pool.imap_unordered(read_gps, todo, chunksize=4):
        pass
  path = os.path.join(DIR, "lane_memory_visits.jsonl")
  if os.path.exists(path):
    os.remove(path)               # made here by an earlier run, from the same drives
  events, sec, frames, worst = replay(path)
  for r, e in events:
    if e["event"] == "would" or (e["event"] == "turn" and e["woulds"]):
      print(r[:8], json.dumps({k: v for k, v in e.items() if k not in ("when",)}, ensure_ascii=False))
  show([e for _, e in events])
  print(f"{frames} frames, {sec * 1e3:.3f} ms each, longest {worst * 1e3:.1f} ms; {path}")


if __name__ == "__main__":
  main()
