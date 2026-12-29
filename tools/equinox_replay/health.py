#!/usr/bin/env python3
"""The state of the car itself at the end of every drive on this PC: tires, fuel, oil, battery, temperatures, kilometres, trouble codes.

  python health.py     work it out where it is missing, and print the table

Everything is taken from the raw CAN, bus 0, of every log of a drive. The particulate filter: when it was burnt clean, for how long, whether to
the end, and how long the engine ran cold (that is when the soot builds up).
"""
import json
import os
import time
from multiprocessing import Pool

import numpy as np

import canread
import dtc
import ingest
import trip
from config import CACHE, local_rlogs, routes

VERSION = 4
DIR = os.path.join(CACHE, "health")
SEEN = os.path.join(CACHE, "health_seen.json")     # the problems the owner has confirmed: the window does not open by itself for them again
PROCESSES = 5

ENGINE = 0xC9             # ECMEngineStatus.EngineRPM: bytes 1-2, 1/4 rpm
ODOMETER = 0x120          # bytes 1-3, 1/64 km. Its differences are the ECU's kilometres since a regeneration
BATTERY = 0x12A           # byte 3, 0.1 V + 3. 0x3F3 byte 4 is the same voltage in 1/4 V: 2.51 counts to one in 79 drives, 2.5 expected
OIL = 0x3F9               # byte 6, /255: engine oil life. Inferred from the owner's 55 %, not compared with the cluster yet
TEMPERATURE = 0x4C1       # byte 2 the coolant, C + 40; byte 4 outside, (C + 40) * 2
FUEL = trip.LEVEL         # byte 5, /255 of the tank
TIRES = 0x52A             # EquinoxTirePressure, 4 kPa: byte 2 left front, 3 left rear, 4 right front, 5 right rear
ANSWER = 0x7E8            # the engine's answers, only there while the owner's OBD device asks
SOOT, SINCE = bytes.fromhex("0462336a"), bytes.fromhex("05623039")     # % of the level that starts a regeneration; km since the last one
PRESSURE = bytes.fromhex("046220f4")      # kPa between the two sides of the filter: from a community list, and it follows the exhaust flow
REGEN = trip.PEDAL        # byte 2 bit 3: the filter is being burnt clean (EquinoxDpfRegen)
WANTED = {ENGINE, ODOMETER, BATTERY, OIL, TEMPERATURE, FUEL, TIRES, ANSWER, REGEN} | dtc.TOLD | set(dtc.ANSWERS)
RUNNING_RPM = 500
SETTLED_S = 5.            # [s] after the engine started, for the charging voltage
REGEN_S = 60.             # [s] a regeneration lasts at least; five logged ones took 7.9-9.6 min
REGEN_GAP_S = 5.          # [s] without the bit inside one
CUT_S = 3.                # [s] the engine stopped, or the logs ended, so close to the end of a regeneration: it was cut off
SETTLED_SOOT_S = 185.     # [s] SOOT_SETTLE_TIME in equinox_dpf.py: the engine tells the old % for so long after a regeneration
COLD = 75                 # [C] the coolant: soot rose by 61 % in 88 min below it, and by -1.5 % in 333 min above it (79 drives, 2026-12-29)
SAMPLE_S = 5.             # [s] a coolant value counts for this long at most
RESTING_KM = 40.          # after a regeneration the soot is at its lowest: 25-32 %, but it can take the engine 10 min to say so
RECENT = 3                # the last regenerations whose distance tells when the next one comes
SAME_KM = 5.              # two regenerations nearer than this are one, seen in the logs and told by the engine
RANGE_KM = 100.           # the last drives whose km/L tells how far the fuel goes


def read(paths):
  """paths: every log of one drive, in order."""
  parts, sizes = [], []
  for path in paths:
    try:
      parts.append(canread.read(path, WANTED))
    except Exception:           # a log that was cut off in the wrong place: go on with the others
      continue
    sizes.append(np.full(len(parts[-1][0]), path in (paths[0], paths[-1])))
  if not sum(len(p[0]) for p in parts):
    return None
  t, address, data, _ = (np.concatenate([p[i] for p in parts]) for i in range(4))
  edge = np.concatenate(sizes)         # in the first or the last log
  data = data.astype(int)
  at = {a: np.flatnonzero(address == a) for a in WANTED}

  def last(a, value, good=None):
    rows = data[at[a]]
    if good is not None:
      rows = rows[good(rows)]
    return value(rows[-1].tolist()) if len(rows) else None

  def number(rows, first, count):
    return sum(rows[:, first + k] << 8 * (count - 1 - k) for k in range(count))

  rpm = number(data[at[ENGINE]], 1, 2) / 4
  runs = rpm >= RUNNING_RPM
  ran_at = t[at[ENGINE][runs][0]] if runs.any() else None
  before = lambda rows, where: np.searchsorted(at[where], rows, "right") - 1     # the newest message of another address at that moment, -1 none

  # volts before the engine turned, until it ran, and with it
  volts = at[BATTERY][edge[at[BATTERY]]]
  volts = volts[before(volts, ENGINE) >= 0]
  volt, turning = data[volts, 3] / 10 + 3, rpm[before(volts, ENGINE)] if len(rpm) else np.zeros(0)
  early = t[volts] < ran_at if ran_at is not None else np.ones(len(volts), bool)
  standing = volt[early & (turning == 0)]
  rest = standing[0] if len(standing) else None
  running = volt[~early & (turning >= RUNNING_RPM) & (t[volts] - (ran_at or 0) > SETTLED_S)]

  codes = {}                # {(module, code, failure type): status bits, all that were set at some time of the drive}
  for a in sorted(dtc.TOLD | set(dtc.ANSWERS)):
    for row in np.unique(data[at[a]], axis=0).tolist():
      found = dtc.decode(a, row)
      if found:
        codes[found[:3]] = codes.get(found[:3], 0) | found[3]

  answers = at[ANSWER]
  def answered(head):
    rows = answers[(data[answers][:, :4] == list(head)).all(1)]
    return t[rows], data[rows]
  soot_t, soot = answered(SOOT)
  since_t, since = answered(SINCE)
  km = at[ODOMETER]
  burnt = []                # [km] where the engine says it burnt the filter clean, each place once
  for when, n in zip(since_t, number(since, 4, 2)):
    k = np.searchsorted(t[km], when, "right") - 1
    place = k >= 0 and round(float(number(data[km[[k]]], 1, 3)[0]) / 64 - float(n), 1)
    if k >= 0 and all(abs(place - q) > SAME_KM for q in burnt):
      burnt.append(place)
  _, pressure = answered(PRESSURE)

  measured = at[TEMPERATURE][data[at[TEMPERATURE], 2] > 0]                       # 0: not measured yet
  coolant = data[measured, 2] - 40
  cold = warm = 0.
  if len(measured) and len(rpm):
    step = np.clip(np.diff(t[measured], append=t[measured[-1]]), 0, SAMPLE_S) * (rpm[np.maximum(before(measured, ENGINE), 0)] >= RUNNING_RPM)
    cold, warm = float(step[coolant < COLD].sum()), float(step[coolant >= COLD].sum())

  return {
    "tires": last(TIRES, lambda d: [d[k] * 4 for k in (2, 4, 3, 5)],             # [kPa] left front, right front, left rear, right rear
                  lambda q: ((q[:, :2] & 3) == 0).all(1) & (q[:, 2:6] > 0).all(1) & (q[:, 2:6] < 255).all(1)),
    "fuel": last(FUEL, lambda d: round(d[5] / 255 * trip.TANK, 1)),
    "oil": last(OIL, lambda d: round(d[6] / 2.55, 1)),
    "odometer": last(ODOMETER, lambda d: round(int.from_bytes(bytes(d[1:4]), "big") / 64, 1)),
    "coolant": last(TEMPERATURE, lambda d: d[2] - 40),
    "outside": last(TEMPERATURE, lambda d: d[4] / 2 - 40),
    "charge": round(float(np.median(running)), 1) if len(running) else None,
    "rest": None if rest is None else round(float(rest), 1),
    "start": None if rest is None or ran_at is None else round(float(volt[early].min()), 1),
    "soot": int(soot[-1, 4]) if len(soot) else None, "since": int(number(since, 4, 2)[-1]) if len(since) else None,
    "hottest": int(coolant.max()) if len(coolant) else None,
    "codes": [[*k, status] for k, status in sorted(codes.items())],
    "soot_low": int(soot[:, 4].min()) if len(soot) else None, "burnt": burnt,
    "cold": round(cold), "warm": round(warm), "pressure": int(pressure[:, 4].max()) if len(pressure) else None,
    "regens": regens(t, data, at, runs, number, before, soot_t, soot),
  }


def regens(t, data, at, runs, number, before, soot_t, soot):
  """[{at: [s] since the logs begin, length [s], cut: not to its end, odometer: at its end, oil: [%] before and after, soot: the lowest % told later in the drive}]"""
  rows = at[REGEN]
  on = rows[data[rows, 2] >> 3 & 1 == 1]
  if not len(on):
    return []
  out = []
  for part in np.split(on, np.flatnonzero(np.diff(t[on]) > REGEN_GAP_S) + 1):
    first, end = part[0], part[-1]
    if t[end] - t[first] < REGEN_S:
      continue
    stopped = at[ENGINE][~runs]
    near = (t[stopped] > t[end] - CUT_S) & (t[stopped] < t[end] + CUT_S)
    km, oil = at[ODOMETER], at[OIL]
    life = lambda row: round(data[oil[max(before(row, OIL), 0)], 6] / 2.55, 1) if len(oil) else None
    later = soot[soot_t > t[end] + SETTLED_SOOT_S]
    out.append({"at": round(float(t[first] - t[0])), "length": round(float(t[end] - t[first])), "cut": bool(near.any() or t[rows[-1]] - t[end] < CUT_S),
                "odometer": round(float(number(data[km[[max(before(end, ODOMETER), 0)]]], 1, 3)[0]) / 64, 1) if len(km) else None,
                "oil": [life(first), life(rows[-1])], "soot": int(later[:, 4].min()) if len(later) else None})
  return out


# *** every drive ***

def _path(route):
  return os.path.join(DIR, route + ".json")


def _saved(route, stamp):
  try:
    with open(_path(route), encoding="utf8") as f:
      data = json.load(f)
    return data if data["stamp"] == stamp else None
  except (OSError, ValueError, KeyError):
    return None


def _items():
  """[(route, the logs to read, the stamp of its result)], the oldest first."""
  logs, out = local_rlogs(), []
  for route, segments in routes(logs).items():
    paths = [logs[f"{route}--{n}"] for n in segments]
    out.append((route, paths, [VERSION, segments[0], segments[-1], len(paths), sum(os.path.getsize(p) for p in paths)]))
  return out


def todo():
  """The newest first: that is the one the window warns about."""
  return [q for q in reversed(_items()) if _saved(q[0], q[2]) is None]


def job(item):
  route, paths, stamp = item
  try:
    result = read(paths)
    os.makedirs(DIR, exist_ok=True)
    tmp = f"{_path(route)}.{os.getpid()}"
    with open(tmp, "w", encoding="utf8") as f:
      json.dump({"stamp": stamp, "result": result}, f)
    os.replace(tmp, _path(route))
    return route, None
  except Exception as x:
    return route, repr(x)[:200]


def trouble(drives):
  """[every code of these drives, the one seen last first]. The status is that of the last drive that had it."""
  out = {}
  for i, q in enumerate(drives):
    for module, code, kind, status in q["codes"]:
      c = out.setdefault((module, code), {"key": f"code:{module:02X}:{code}", "code": code, "module": dtc.module_name(module), **dtc.explain(code), "drives": 0})
      if c.get("route") != q["route"]:
        c.update(route=q["route"], ago=len(drives) - 1 - i, kind=kind, drives=c["drives"] + 1, current=False, lamp=False)
      c["current"] |= bool(status & dtc.CURRENT)
      c["lamp"] |= bool(status & dtc.CURRENT and status & dtc.LAMP)
  return sorted(out.values(), key=lambda c: (c["ago"], not c["lamp"], not c["current"], c["key"]))


def soot_filter(drives):
  """{burns: every regeneration known, the oldest first, left: km to the next one at the recent rate, cold, warm: [s] since the last one, with_cold/with_warm: between the last two}.

  A burn: {odometer, km: since the one before, route, length, cut, oil: None when no log here has it, after: soot % once it had settled}
  """
  burns = []
  for q in drives:
    for place in q["burnt"]:
      if all(abs(place - b["odometer"]) > SAME_KM for b in burns):
        burns.append({"odometer": place, "route": None, "length": None, "cut": False, "oil": None, "after": None})
    for g in q["regens"]:
      if g["odometer"] is None:
        continue
      burns = [b for b in burns if b["route"] or abs(b["odometer"] - g["odometer"]) > SAME_KM]      # the engine's own word for the same one
      burns.append({"odometer": g["odometer"], "route": q["route"], "length": g["length"], "cut": g["cut"], "oil": g["oil"], "after": g["soot"]})
  burns.sort(key=lambda b: b["odometer"])
  for i, b in enumerate(burns):
    b["km"] = round(b["odometer"] - burns[i - 1]["odometer"]) if i else None
    end = min([b["odometer"] + RESTING_KM] + [n["odometer"] - SAME_KM for n in burns[i + 1:i + 2]])
    low = [q["soot_low"] for q in drives if q["odometer"] and q["soot_low"] and b["odometer"] < q["odometer"] < end and q["route"] != b["route"]]
    if b["route"]:
      b["after"] = min(low + [b["after"]] * (b["after"] is not None), default=None)
  out = {"burns": burns, "left": None, "cold": 0, "warm": 0, "with_cold": 0, "with_warm": 0}
  if burns:
    last, before = burns[-1]["odometer"], burns[-2]["odometer"] if len(burns) > 1 else None
    for q in drives:
      if q["odometer"] is None or any(g["odometer"] and abs(g["odometer"] - last) < SAME_KM for g in q["regens"]):
        if q["odometer"] is not None and before is not None:        # the drive it burnt in: its cold start was before it
          out["with_cold"] += q["cold"]
          out["with_warm"] += q["warm"]
      elif q["odometer"] > last:
        out["cold"] += q["cold"]
        out["warm"] += q["warm"]
      elif before is not None and q["odometer"] > before and not any(g["odometer"] and abs(g["odometer"] - before) < SAME_KM for g in q["regens"]):
        out["with_cold"] += q["cold"]
        out["with_warm"] += q["warm"]
    recent = [b["km"] for b in burns[-RECENT:] if b["km"]]
    now = [q["odometer"] for q in drives if q["odometer"] is not None]
    if recent:
      out["mean"] = round(sum(recent) / len(recent))
      out["left"] = max(0, round(out["mean"] - (now[-1] - last)))
  return out


def seen(new=None):
  """{problem: its level} the owner has confirmed. new replaces it."""
  if new is not None:
    with open(SEEN + ".tmp", "w", encoding="utf8") as f:
      json.dump(new, f)
    os.replace(SEEN + ".tmp", SEEN)
    return new
  try:
    with open(SEEN, encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


def summary():
  """For the window: {drives: the oldest first, codes: trouble(), seen: seen(), dpf: soot_filter(), km_l: of the last drives}."""
  drives, logs = [], local_rlogs()
  segments, trips = routes(logs), []
  for route, _, stamp in _items():
    data = _saved(route, stamp)
    if not data or not data["result"]:
      continue
    q = data["result"]
    drives.append({"route": route, **q})
    t = (trip.saved(route, segments[route], logs) or {}).get("result")
    if t:
      trips.append(t)
  km = litres = 0.
  for t in reversed(trips):
    if km >= RANGE_KM:
      break
    km, litres = km + t["distance"] / 1e3, litres + t["fuel"]
  return {"drives": drives, "codes": trouble(drives), "seen": seen(), "dpf": soot_filter(drives), "tank": trip.TANK, "km_l": round(km / litres, 2) if km > 10 and litres > 0 else None}


def main():
  jobs, start = todo(), time.monotonic()
  with Pool(PROCESSES, initializer=ingest.low_priority) as pool:
    for route, err in pool.imap_unordered(job, jobs):
      if err:
        print(route, err)
  print(f"{len(jobs)} drives read in {time.monotonic() - start:.0f} s")
  data = summary()
  for q in data["drives"]:
    print(q["route"][:8], *(f"{k} {v}" for k, v in q.items() if k != "route"), sep="  ")
  for c in data["codes"]:
    print(c)
  print({k: v for k, v in data.items() if k not in ("drives", "codes")})


if __name__ == "__main__":
  main()
