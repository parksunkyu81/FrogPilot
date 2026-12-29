#!/usr/bin/env python3
"""The state of the car itself at the end of every drive on this PC: tires, fuel, oil, battery, temperatures, kilometres, trouble codes.

  python health.py     work it out where it is missing, and print the table

The values change slowly: they come from the first and the last log of a drive. The trouble codes and the hottest coolant can come up
at any time, so they are looked for in every log. Everything is taken from the raw CAN, bus 0.
"""
import json
import os
import statistics
import time
from multiprocessing import Pool

import dtc
import ingest
import trip
from config import CACHE, local_rlogs, routes

VERSION = 2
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
ALWAYS = {TEMPERATURE} | dtc.TOLD | set(dtc.ANSWERS)      # in every log
WANTED = ALWAYS | {ENGINE, ODOMETER, BATTERY, OIL, TEMPERATURE, FUEL, TIRES, ANSWER}
RUNNING_RPM = 500
SETTLED_S = 5.            # [s] after the engine started, for the charging voltage
REGEN_S = 60.             # [s] of regeneration in a drive that make it one
RANGE_KM = 100.           # the last drives whose km/L tells how far the fuel goes


def read(paths):
  """paths: every log of one drive, in order."""
  import zstandard
  log = ingest.schema()
  last, rest, lowest, running = {}, None, None, []     # the last bytes of each message; volts before the engine turned, until it ran, and with it
  soot = since = rpm = ran_at = hottest = None
  codes = {}                # {(module, code, failure type): status bits, all that were set at some time of the drive}
  for path in paths:
    wanted = WANTED if path in (paths[0], paths[-1]) else ALWAYS
    with open(path, "rb") as f:
      raw = zstandard.ZstdDecompressor().stream_reader(f).read()
    try:
      for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
        try:
          if e.which() != "can":
            continue
        except Exception:       # a message this schema does not know
          continue
        t = e.logMonoTime * 1e-9
        for m in e.can:
          if m.src != 0 or m.address not in wanted:
            continue
          d = m.dat
          if m.address in dtc.TOLD or m.address in dtc.ANSWERS:
            found = dtc.decode(m.address, d)
            if found:
              codes[found[:3]] = codes.get(found[:3], 0) | found[3]
            continue
          if m.address == TEMPERATURE and d[2]:           # 0: not measured yet
            hottest = d[2] - 40 if hottest is None else max(hottest, d[2] - 40)
          if m.address == ENGINE:
            rpm = int.from_bytes(d[1:3], "big") / 4
            if rpm >= RUNNING_RPM and ran_at is None:
              ran_at = t
          elif m.address == BATTERY:
            volt = d[3] / 10 + 3
            if ran_at is not None:
              if rpm >= RUNNING_RPM and t - ran_at > SETTLED_S:
                running.append(volt)
            elif rpm is not None:
              if rpm == 0 and rest is None:
                rest = volt
              lowest = volt if lowest is None else min(lowest, volt)
          elif m.address == TIRES:
            if not (d[0] & 3 or d[1] & 3) and all(0 < q < 255 for q in d[2:6]):
              last[TIRES] = d
          elif m.address == ANSWER:
            if d[:4] == SOOT:
              soot = d[4]
            elif d[:4] == SINCE:
              since = int.from_bytes(d[4:6], "big")
          else:
            last[m.address] = d
    except Exception:           # the last segment of a drive can be cut off: keep what was read
      pass
  if not last:
    return None

  def get(address, value):
    return value(last[address]) if address in last else None

  return {
    "tires": get(TIRES, lambda d: [d[k] * 4 for k in (2, 4, 3, 5)]),        # [kPa] left front, right front, left rear, right rear
    "fuel": get(FUEL, lambda d: round(d[5] / 255 * trip.TANK, 1)),
    "oil": get(OIL, lambda d: round(d[6] / 2.55, 1)),
    "odometer": get(ODOMETER, lambda d: round(int.from_bytes(d[1:4], "big") / 64, 1)),
    "coolant": get(TEMPERATURE, lambda d: d[2] - 40),
    "outside": get(TEMPERATURE, lambda d: d[4] / 2 - 40),
    "charge": round(statistics.median(running), 1) if running else None,
    "rest": None if rest is None else round(rest, 1),
    "start": None if rest is None or ran_at is None else round(lowest, 1),
    "soot": soot, "since": since, "hottest": hottest,
    "codes": [[*k, status] for k, status in sorted(codes.items())],
  }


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
  """For the window: {drives: the oldest first, codes: trouble(), seen: seen(), km_l: of the last drives, regen: {odometer, route} of the last regeneration known}."""
  drives, regen, logs = [], None, local_rlogs()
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
    if q["odometer"] is None:
      continue
    if t and t["dpf"] >= REGEN_S:
      regen = {"odometer": q["odometer"] - (q["since"] or 0), "route": route}
    elif q["since"] is not None and (regen is None or q["odometer"] - q["since"] > regen["odometer"] + 5):     # one that no log here has
      regen = {"odometer": q["odometer"] - q["since"], "route": None}
  km = litres = 0.
  for t in reversed(trips):
    if km >= RANGE_KM:
      break
    km, litres = km + t["distance"] / 1e3, litres + t["fuel"]
  return {"drives": drives, "codes": trouble(drives), "seen": seen(), "tank": trip.TANK, "km_l": round(km / litres, 2) if km > 10 and litres > 0 else None, "regen": regen}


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
