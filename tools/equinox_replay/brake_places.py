#!/usr/bin/env python3
"""Where the driver brakes (frogpilot/controls/lib/equinox_brake_places.py), learned on this PC from the logged drives.

  python brake_places.py        every drive here, in order -> <cache>/brake_places/brake_places.bin, and what is in it

The file belongs in /data/log/equinox/ on the comma 3, which reads it when a drive starts: it then knows the roads driven so far instead of
starting from nothing. It holds places the driver goes to: never commit it. Nothing is written to the comma 3 here, and a file already there
has points of its own: put this one there only while there is none.
"""
import importlib
import os
import time

import numpy as np

import carcode
import ingest
import turn_memory
from config import CACHE, local_rlogs
from drive import Drive, available

OUT = os.path.join(CACHE, "brake_places", "brake_places.bin")
FRAME = 0.05               # s, the planner's


def learn(item):
  """One drive through the car's code: (when it began, its points)."""
  ingest.low_priority()
  route, segments = item
  carcode.load(carcode.NOW)
  bp = importlib.import_module("openpilot.frogpilot.controls.lib.equinox_brake_places")
  nothing = 0., np.zeros(0, bp.POINT)
  d = Drive(route, segments)
  files = [turn_memory.gps_path(f"{route}--{n}") for n in segments]
  fixes = np.vstack([np.load(f) for f in files if os.path.exists(f)] or [np.zeros((0, 7))])
  if not d.ok or not d.wall or not len(fixes):
    return nothing
  fixes = fixes[np.argsort(fixes[:, 0], kind="stable")]
  gps = [bp.Gps(t=t, la=la, lo=lo, error=error, ok=bool(ok), speed=speed, bearing=bearing) for t, la, lo, error, ok, speed, bearing in fixes.tolist()]
  k = np.arange(0, len(d.t), round(FRAME / ingest.DT))
  t, last = d.t[k], np.searchsorted(fixes[:, 0], d.t[k], side="right") - 1
  points = []
  places = bp.BrakePlaces(None, log=lambda line: None, later=lambda job, *args: job(*args))
  places.store.append = points.append
  for now, i, v, brake, gas in zip(t.tolist(), last.tolist(), d["v"][k].tolist(), (d["brake"][k] > .5).tolist(), (d["gas"][k] > .5).tolist(), strict=True):
    places.update(now, d.wall + now, bp.LOG, v, brake, gas, gps[i] if i >= 0 else None)
  points.append(np.array(places.saved, bp.POINT))
  return d.wall + t[0], np.concatenate(points)


def main():
  avail, logs = available(), local_rlogs()
  names = [f"{route}--{n}" for route, segments in avail.items() for n in segments]
  want = [(n, logs[n]) for n in names if n in logs and not os.path.exists(turn_memory.gps_path(n))]
  if want:
    turn_memory.pool(turn_memory.read_gps, want, 5)
  start = time.time()
  with turn_memory.Pool(turn_memory.PROCESSES) as p:
    drives = sorted(p.map(learn, sorted(avail.items(), key=lambda q: -len(q[1])), chunksize=1), key=lambda q: q[0])
  points = np.concatenate([q[1] for q in drives])
  os.makedirs(os.path.dirname(OUT), exist_ok=True)
  tmp = OUT + ".tmp"
  points.tofile(tmp)
  os.replace(tmp, OUT)
  print(f"주행 {sum(len(q[1]) > 0 for q in drives)}개, {len(points) / 100:.0f} km, {points.nbytes / 1e6:.1f} MB, {time.time() - start:.0f}초 -> {OUT}")


if __name__ == "__main__":
  main()
