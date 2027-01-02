#!/usr/bin/env python3
"""Every regeneration of the particulate filter, with the state of the car while it burnt.

  python dpf_history.py     work out what is missing, and print the list

health.py finds the regenerations. Here each one gets what the raw CAN of its drive says about the car in those minutes, once, and the list is kept
in dpf_history.json in the cache, which starts as a copy of the one in rlogs: it is no cache, a regeneration stays in it when its logs are deleted. One whose logs were never on this PC has only the
kilometres, from the engine's own word (health.SINCE).
"""
import json
import os
import threading
from multiprocessing import Pool

import numpy as np

import canread
import health
import ingest
import trip
from config import CACHE, RLOGS, local_rlogs, routes

VERSION = 1
SHARED = os.path.join(RLOGS, "dpf_history.json")       # kept by the tool in equinox-custom: only read here
FILE = os.path.join(CACHE, "dpf_history.json")
SPEED = 0x3E9                 # ECMVehicleSpeed.VehicleSpeed: bytes 0-1, 0.01 mph
KPH_PER_COUNT = 0.01 * 1.609344
STOPPED_KPH = 1.
fuel_counter = trip._car("equinox_trip")          # EquinoxFuelUsed: its scale, and what is no fuel use but the counter going back a little
SOOT_BEFORE_S = 600.          # [s] the % told so long before the start still counts as the one it began at
WHOLE = .8                    # the part of the way between two regenerations that has to be in the logs to tell how much of it was cold

lock = threading.Lock()


# *** the car in those minutes ***

def state(paths, begin, length):
  """paths: every log of the drive in order. begin: [s] since the first message health.py reads there."""
  parts = []
  for path in paths:
    try:
      parts.append(canread.read(path, health.WANTED | {SPEED}))
    except Exception:           # as in health.read()
      continue
  t, address, data = (np.concatenate([p[i] for p in parts]) for i in range(3))
  data = data.astype(int)
  start = t[np.flatnonzero(address != SPEED)[0]] + begin
  end = start + length

  def rows(a):
    """The messages in those minutes, with the last one before them in front."""
    at = np.flatnonzero(address == a)
    first, stop = np.searchsorted(t[at], start, "right"), np.searchsorted(t[at], end, "right")
    return data[at[max(first - 1, 0):stop]]

  def number(r, first, count):
    return sum(r[:, first + k] << 8 * (count - 1 - k) for k in range(count))

  km, fuel, oil, volts, rpm, speed, level = (rows(a) for a in (health.ODOMETER, trip.FUEL, health.OIL, health.BATTERY, health.ENGINE, SPEED, health.FUEL))
  warm = rows(health.TEMPERATURE)
  warm = warm[warm[:, 2] > 0]
  kph = number(speed, 0, 2) * KPH_PER_COUNT
  steps = np.diff(number(fuel, 1, 3)) % fuel_counter.COUNTER_SIZE
  answers = np.flatnonzero((address == health.ANSWER) & (data[:, :4] == list(health.SOOT)).all(1) & (t < start) & (t > start - SOOT_BEFORE_S))
  one = lambda values, digits=0: round(float(values), digits) if digits else round(float(values))
  return {
    "distance": one((number(km, 1, 3)[-1] - number(km, 1, 3)[0]) / 64, 1) if len(km) else None,             # [km]
    "speed": one(kph.mean()) if len(kph) else None, "stopped": one(100 * (kph < STOPPED_KPH).mean()) if len(kph) else None,        # [km/h], [%] of the time
    "rpm": one(np.median(number(rpm, 1, 2)) / 4) if len(rpm) else None,
    "fuel_used": one(steps[steps <= fuel_counter.MAX_COUNTER_STEP].sum() * fuel_counter.LITERS_PER_COUNT, 2) if len(fuel) else None,                # [L]
    "fuel_left": one(level[0, 5] / 255 * trip.TANK) if len(level) else None,                                # [L] when it began
    "oil_left": one(oil[0, 6] / 2.55, 1) if len(oil) else None,
    "coolant": [int(warm[0, 2] - 40), int(warm[:, 2].max() - 40)] if len(warm) else None,                   # when it began, the highest
    "outside": one(warm[0, 4] / 2 - 40, 1) if len(warm) else None,
    "volt": one(np.median(volts[:, 3]) / 10 + 3, 1) if len(volts) else None,
    "soot_before": int(data[answers[-1], 4]) if len(answers) else None,
  }


def job(item):
  key, paths, begin, length = item
  try:
    return key, state(paths, begin, length), None
  except Exception as x:
    return key, None, repr(x)[:200]


# *** the list ***

def _load():
  """[burn], the oldest first."""
  for file in (FILE, SHARED):
    try:
      with open(file, encoding="utf8") as f:
        return json.load(f)["burns"]
    except FileNotFoundError:
      continue
  return []


def _save(burns):
  os.makedirs(CACHE, exist_ok=True)
  with open(FILE + ".tmp", "w", encoding="utf8") as f:
    json.dump({"burns": burns}, f, ensure_ascii=False, indent=1)
  os.replace(FILE + ".tmp", FILE)


def merge(kept, found):
  """kept: the list so far, found: what the logs on this PC say now. A regeneration known only by the engine's word gives way to its logs, never the other way."""
  out = []
  for b in found:
    old = next((k for k in kept if abs(k["odometer"] - b["odometer"]) < health.SAME_KM), None)
    if old and old["route"] and not b["route"]:
      b = old
    elif old:
      b = {**old, **{k: v for k, v in b.items() if v is not None or k not in old}}
    out.append(b)
  out += [k for k in kept if all(abs(k["odometer"] - b["odometer"]) >= health.SAME_KM for b in found)]
  out.sort(key=lambda b: b["odometer"])
  for i, b in enumerate(out):
    b["km"] = round(b["odometer"] - out[i - 1]["odometer"]) if i else None
  return out


def cold_share(drives, metres, first, last):
  """[%] of the engine's time below health.COLD between two regenerations at these kilometres, None when too much of the way is not in the logs.

  A drive goes with the regeneration it ends in or comes before."""
  here = lambda q, place: any(g["odometer"] and abs(g["odometer"] - place) < health.SAME_KM for g in q["regens"])
  some = [q for q in drives if q["odometer"] and (here(q, last) or first < q["odometer"] < last and not here(q, first))]
  cold, warm = (sum(q[k] for q in some) for k in ("cold", "warm"))
  if cold + warm == 0 or sum(metres.get(q["route"], 0) for q in some) < WHOLE * (last - first) * 1000:
    return None
  return round(100 * cold / (cold + warm))


def refresh():
  """(the list with what the logs on this PC say now, the ones whose state is still to be read, the drives). Keeps the list."""
  with lock:
    drives, trips = health.summary()["drives"], {d["route"]: d for d in trip.kept()[0]}
    metres = {route: d["distance"] for route, d in trips.items()}
    kept, by_route = _load(), {q["route"]: q for q in drives}
    before = json.dumps(kept)
    burns = merge(kept, [{**b} for b in health.soot_filter(drives)["burns"]])
    todo = []
    for i, b in enumerate(burns):
      q = by_route.get(b["route"])
      if q:
        g = next((g for g in q["regens"] if g["odometer"] == b["odometer"]), None)
        if g and b["route"] in trips:
          b["start"] = trips[b["route"]]["start"] + g["at"]
        if g:
          b["at"], b["tires"] = g["at"], q["tires"]
          if b.get("version") != VERSION:
            todo.append(b)
      elif not b["route"]:
        # When it was is only known by the drives around it
        times = [(q["odometer"], trips[q["route"]]["start"]) for q in drives if q["odometer"] and q["route"] in trips]
        b["from"] = max((s for km, s in times if km < b["odometer"]), default=b.get("from"))
        b["until"] = min((s for km, s in times if km > b["odometer"]), default=b.get("until"))
      if i:
        share = cold_share(drives, metres, burns[i - 1]["odometer"], b["odometer"])
        b["cold"] = b.get("cold") if share is None else share
    if json.dumps(burns) != before:
      _save(burns)
    return burns, todo, drives


def work(progress=lambda done, total: None):
  """Reads the state of the car for the regenerations that do not have it yet. [error]"""
  _, todo, _ = refresh()
  if not todo:
    return []
  logs, errors, done = local_rlogs(), [], {}
  segments = routes(logs)
  items = [(b["odometer"], [logs[f"{b['route']}--{n}"] for n in segments[b["route"]]], b["at"], b["length"]) for b in todo]
  progress(0, len(items))
  with Pool(min(health.PROCESSES, len(items)), initializer=ingest.low_priority) as pool:
    for i, (key, found, err) in enumerate(pool.imap_unordered(job, items), 1):
      progress(i, len(items))
      if err:
        errors.append(f"{key} km: {err}")
      else:
        done[key] = found
  with lock:
    burns = _load()
    for b in burns:
      if b["odometer"] in done:
        b.update(done[b["odometer"]], version=VERSION)
    _save(burns)
  return errors


def summary():
  """For the window: {burns: the oldest first, now: the kilometres at the end of the last drive}."""
  burns, todo, drives = refresh()
  return {"burns": burns, "reading": len(todo), "now": next((q["odometer"] for q in reversed(drives) if q["odometer"]), None)}


def main():
  for err in work():
    print(err)
  for b in summary()["burns"]:
    print(b)


if __name__ == "__main__":
  main()
