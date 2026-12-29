#!/usr/bin/env python3
"""The trip summary the car shows in P (equinox_trip_summary.cc), for every drive on this PC, and the sums by week and month.

  python trip.py [start of a route name]     work it out where it is missing, and print the table
  python trip.py --to-car                    give the comma 3 the drives its own list (equinox_trip_history.py) does not have

The car's own classes are run on the log. What goes in is taken from the raw CAN, so the drives from before the car had
this summary have one, too.
"""
import importlib.util
import json
import os
import subprocess
import sys
import time
import types
from multiprocessing import Pool
from unittest.mock import MagicMock, patch

import device
import ingest
from config import CACHE, REPO, local_rlogs, routes

VERSION = 4
DIR = os.path.join(CACHE, "trip")
PROCESSES = 5
FUEL, LEVEL, PEDAL, CRUISE = 0x3F9, 0x4D1, 0x1A1, 0x3D1     # EquinoxFuelUsed, EquinoxFuelLevel, AcceleratorPedal, ECMCruiseControl on bus 0 (gm_global_a_powertrain.dbc)
TANK = 52                      # [L] TANK_LITERS in equinox_hud.cc
REGEN_TIMEOUT = 1.             # [s] DPF_REGEN_TIMEOUT_NS in gm/carstate.py
CUT_TIMEOUT = 1.               # [s] FUEL_CUT_TIMEOUT_NS there
GAP = 1.                       # [s] between two carStates: a part of the log is missing


def _car(name, **stubs):
  """One file of the car's code, by itself: opendbc cannot be loaded on Windows."""
  spec = importlib.util.spec_from_file_location(name, os.path.join(REPO, "frogpilot/controls/lib", name + ".py"))
  module = importlib.util.module_from_spec(spec)
  with patch.dict(sys.modules, stubs):
    spec.loader.exec_module(module)
  return module


history = _car("equinox_trip_history")


def _classes():
  names = ("opendbc", "opendbc.car", "opendbc.car.carlog", "opendbc.car.isotp_parallel_query")
  stubs = {n: types.ModuleType(n) for n in names}
  stubs[names[2]].carlog = stubs[names[3]].IsoTpParallelQuery = MagicMock()
  return _car("equinox_trip").EquinoxTrip, _car("equinox_dpf", **stubs).EquinoxDpf


def read(paths):
  """paths: the logs of one drive in order."""
  import zstandard
  log = ingest.schema()
  EquinoxTrip, EquinoxDpf = _classes()
  trip, dpf = EquinoxTrip(), EquinoxDpf()
  counter = regen = price = level = 0
  cut = False
  clock = None                   # wall time - log time, by the last word: at the start of a drive it can be wrong
  regen_at = cut_at = started = first = last = None
  total, holes = 0., 0
  for path in paths:
    with open(path, "rb") as f:
      raw = zstandard.ZstdDecompressor().stream_reader(f).read()
    try:
      for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
        try:
          w = e.which()
        except Exception:       # a message this schema does not know
          continue
        if w == "can":
          for m in e.can:
            if m.src == 0 and m.address == FUEL:
              counter = int.from_bytes(m.dat[1:4], "big")
            elif m.src == 0 and m.address == LEVEL:
              level = m.dat[5]
            elif m.src == 0 and m.address == PEDAL:
              regen, regen_at = 1 + (m.dat[2] >> 3 & 1), e.logMonoTime * 1e-9
            elif m.src == 0 and m.address == CRUISE:
              cut, cut_at = bool(m.dat[2] >> 6 & 1), e.logMonoTime * 1e-9          # EquinoxFuelCut
        elif w == "carState":
          t, c = e.logMonoTime * 1e-9, e.carState
          if last is None:
            first = t
            # From the ignition on, as in the car, unless the beginning of the drive is not here
            total = t - started if started is not None and path is paths[0] else 0.
          elif t - last > GAP:
            # Neither the time nor the distance of a missing part is known: leave its fuel out, too
            holes += 1
            trip.previous_time, trip.previous_counter = None, 0
          else:
            total += max(t - last, 0.)
          last = t
          trip.update(t, c.vEgo, c.standstill, c.canValid, counter, cut and t - cut_at < CUT_TIMEOUT, c.brakePressed)
          dpf.update(t, regen if regen_at is not None and t - regen_at < REGEN_TIMEOUT else 0, 0)
        elif w == "deviceState" and started is None and e.deviceState.startedMonoTime > 0:
          started = e.deviceState.startedMonoTime * 1e-9
        elif w == "clocks" and e.clocks.wallTimeNanos > 0:
          clock = (e.clocks.wallTimeNanos - e.logMonoTime) * 1e-9
        elif w == "initData":
          for p in e.initData.params.entries:
            if p.key == "EquinoxFuelPrice" and bytes(p.value).isdigit():
              price = int(bytes(p.value))
    except Exception:           # the last segment of a drive can be cut off: keep what was read
      pass
  if last is None:
    return None
  return {"total": round(total, 1), "moving": round(trip.moving_time, 1), "distance": round(trip.distance, 1), "fuel": round(trip.fuel, 5),
          "dpf": round(dpf.trip_time, 1), "cut": round(trip.fuel_cut_time, 1), "brakes": trip.brakes, "price": price, "holes": holes,
          "start": round((started if started is not None and os.path.basename(os.path.dirname(paths[0])).endswith("--0") else first) + clock) if clock is not None else 0,
          "left": round(level / 255 * TANK, 2), "tank": TANK}          # at the end of the drive, 0 unknown


# *** every drive ***

def result_path(route):
  return os.path.join(DIR, route + ".json")


def _stamp(route, segments, logs):
  return [VERSION, [[n, os.path.getsize(logs[f"{route}--{n}"])] for n in segments]]


def saved(route, segments, logs):
  """The kept result, or None when there is none for these logs."""
  try:
    with open(result_path(route), encoding="utf8") as f:
      data = json.load(f)
    return data if data["stamp"] == _stamp(route, segments, logs) else None
  except (OSError, ValueError, KeyError):
    return None


def job(item):
  route, segments, logs = item
  try:
    stamp = _stamp(route, segments, logs)
    result = read([logs[f"{route}--{n}"] for n in segments])
    if result is not None and segments != list(range(len(segments))):
      result["holes"] = max(result["holes"], 1)
    os.makedirs(DIR, exist_ok=True)
    tmp = f"{result_path(route)}.{os.getpid()}"
    with open(tmp, "w", encoding="utf8") as f:
      json.dump({"stamp": stamp, "result": result}, f)
    os.replace(tmp, result_path(route))
    return route, None
  except Exception as x:
    return route, repr(x)[:200]


def _item(route, segments, logs):
  return route, segments, {f"{route}--{n}": logs[f"{route}--{n}"] for n in segments}


def todo(prefix=""):
  """The newest drive first."""
  logs = local_rlogs()
  return [_item(r, s, logs) for r, s in sorted(routes(logs).items(), reverse=True) if r.startswith(prefix) and saved(r, s, logs) is None]


def last_price():
  """What the newest drive that knows a fuel price had, 0 when none does."""
  try:
    names = sorted((n for n in os.listdir(DIR) if n.endswith(".json")), reverse=True)
  except OSError:
    return 0
  for name in names:
    with open(os.path.join(DIR, name), encoding="utf8") as f:
      result = json.load(f)["result"]
    if result and result["price"] > 0:
      return result["price"]
  return 0


def summary(route):
  """For the window: worked out now if it is not there yet. None without a log."""
  logs = local_rlogs()
  segments = routes(s for s in logs if s.startswith(route)).get(route)
  if not segments:
    return None
  data = saved(route, segments, logs)
  if data is None:
    with Pool(1, initializer=ingest.low_priority) as pool:
      _, err = pool.apply(job, (_item(route, segments, logs),))
    if err:
      raise RuntimeError(err)
    data = saved(route, segments, logs)
  return data and data["result"] and {**data["result"], "last_price": last_price()}


def kept():
  """[drive] as the car keeps them (equinox_trip_history.py), and how many of them are not whole or not worked out yet."""
  logs = local_rlogs()
  out, holes, missing, newest = [], 0, 0, 0
  for route, segments in sorted(routes(logs).items()):         # the names count up
    data = saved(route, segments, logs)
    r = data and data["result"]
    missing += data is None
    if not r or r["distance"] < history.MIN_DISTANCE:
      continue
    # The clock was never set on this one: it was not before the drive before
    newest = max(newest, r["start"])
    if newest:
      out.append({"route": route, **{k: r[k] for k in history.NUMBERS}, "start": newest})
      holes += r["holes"] > 0
  return out, holes, missing


def sums(price=0):
  """For the window. price: the owner's, for the drives that do not know theirs."""
  drives, holes, missing = kept()
  price = price or history.last_price(drives)
  return {"week": history.groups(drives, "week", price), "month": history.groups(drives, "month", price), "holes": holes, "missing": missing,
          "price": price, "unpriced": sum(d["price"] == 0 for d in drives)}


ADD = r"""
import json, os, sys
P, F = os.getenv("EQ_PARAMS", "/data/params/d"), os.getenv("EQ_LOG", "/data/log/equinox") + "/trips.jsonl"
def text(path):
  try:
    with open(path, encoding="utf8", errors="replace") as f: return f.read()
  except OSError: return ""
if text(P + "/IsOnroad").strip() == "1": print("driving"); sys.exit()
have = set()
for line in text(F).splitlines():
  try: have.add(json.loads(line)["route"])
  except (ValueError, KeyError, TypeError): pass
new = [d for d in json.loads(DRIVES) if d["route"] not in have]
if new:
  os.makedirs(os.path.dirname(F), exist_ok=True)
  with open(F, "a", encoding="utf8") as f: f.write("\n" + "".join(json.dumps(d) + "\n" for d in new))
print(len(new))
"""


def to_car():
  drives, _, missing = kept()
  if missing:
    sys.exit(f"{missing} drives are not worked out yet: run trip.py first")
  found = device.find()
  if not found:
    sys.exit("no comma 3 on this network")
  r = subprocess.run([*device.ssh(found["host"]), "python3 -"], input=(f"DRIVES = {json.dumps(drives)!r}\n" + ADD).encode(), capture_output=True, timeout=60,
                     check=False, creationflags=device.NO_WINDOW)
  said = r.stdout.decode("utf8", "replace").strip()
  if not said.isdigit():
    sys.exit(f"not added: {said or r.stderr.decode('utf8', 'replace')[-300:]}")
  print(f"{said} of {len(drives)} drives added")


def main():
  if sys.argv[1:] == ["--to-car"]:
    return to_car()
  prefix = sys.argv[1] if len(sys.argv) > 1 else ""
  jobs, start = todo(prefix), time.monotonic()
  with Pool(PROCESSES, initializer=ingest.low_priority) as pool:
    for route, err in pool.imap_unordered(job, jobs):
      if err:
        print(route, err)
  print(f"{len(jobs)} drives read in {time.monotonic() - start:.0f} s")
  logs = local_rlogs()
  for route, segments in routes(logs).items():
    r = (saved(route, segments, logs) or {}).get("result") if route.startswith(prefix) else None
    if r:
      print(f"{route}  {r['total'] / 60:5.1f} min  moving {r['moving'] / 60:5.1f}  {r['distance'] / 1e3:6.1f} km  {r['fuel']:6.2f} L"
            f"  {r['distance'] / 1e3 / r['fuel'] if r['fuel'] > .005 else 0:5.1f} km/L  left {r['left']:4.1f} L  cut {r['cut']:5.1f} s  DPF {r['dpf'] / 60:4.1f} min  {r['price']} won  holes {r['holes']}")


if __name__ == "__main__":
  main()
