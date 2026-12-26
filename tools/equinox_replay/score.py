#!/usr/bin/env python3
"""Total drive quality score, 0-100, and the scenes that cost the most points.

  python score.py               score every drive in the cache and print the table
  python score.py --baseline    make baseline.npz again from the reference days (changes every score)

A drive is cut into windows of 2 minutes of movement. Each number of a window is compared with the owner's own windows driven
in similar traffic (average speed, share of standing still): the usual value is 70 points, the best 5% is 100, the worst 5% is 40.
Every point below 100 is handed to a moment of the drive, so the scenes and the score always add up.
"""
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import CACHE, HERE
from drive import Drive, available
from events import detect, faults
from ingest import DT, VERSION as INGEST_VERSION, low_priority, seg_path

VERSION = 5
BASELINE = os.path.join(HERE, "baseline.npz")
REFERENCE_DAYS = ("2026-12-21", "2026-12-25")    # first and last
MIN_KM = 2.
WINDOW = 120.          # [s] of movement
MIN_WINDOW = 60.
NEIGHBOURS = 70        # reference windows a window is compared with
CHUNK = 4.             # [s] continuous losses are placed in pieces of this length

#          name       unit      what the scene is called
METRICS = {
  "track":   ("m/s²", "계획한 길에서 벗어남"),
  "latjerk": ("m/s³", "좌우로 흔들림"),
  "center":  ("m", "차로 가운데에서 벗어남"),
  "jerk":    ("m/s³", "가감속이 급함"),
  "harsh":   ("%", "가감속이 급함"),
  "brake":   ("회/km", "브레이크를 밟음"),
  "gas":     ("회/km", "가스를 밟음"),
  "steer":   ("회/km", "핸들을 직접 잡음"),
}
PARTS = {
  "driver": ("운전자 개입", 25, ("brake", "gas", "steer")),
  "steer":  ("조향", 25, ("track", "latjerk", "center")),
  "accel":  ("가감속", 20, ("jerk", "harsh")),
  "atc":    ("ATC", 20, ()),
  "safety": ("안전", 10, ()),
}
NAMES = list(METRICS)

HARD_BRAKE = -3.0          # [m/s²]
HARD_BRAKE_COST = 25.      # points of the safety part, per hard braking in 10 km
CLOSE_GAP = 0.8            # [s] behind the car ahead; the shortest gap the owner can choose is 1.0
CLOSE_COST = 8.            # points of the safety part, per % of the following time
FAULT_COST = 15.           # points of the safety part, per steering fault in 10 km
SAFETY_KM = 10.            # a shorter drive counts as this long: one event must not empty the part
LATE_POINT_M = 90.         # a turn this far behind the navigation's point can still be the one it meant
FULL_ATC_TURNS = 5         # fewer turns: the ATC part weighs less


def rise(b):
  return np.flatnonzero(np.diff(b.astype(np.int8), prepend=b[:1].astype(np.int8)) == 1)


def smooth(x, n):
  return np.convolve(x, np.ones(n) / n, "same")


def near(b, n):
  return np.convolve(b.astype(np.float32), np.ones(n), "same") > 0.5


def runs(b):
  d = np.diff(np.r_[0, b.astype(np.int8), 0])
  return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1), strict=True))


# *** ATC turns ***

def _corner(d, heading, side, lo, hi, late=False):
  """(first, last, degrees) of the turn to one side between two samples, or None. It starts where the car has turned 10 degrees."""
  if hi - lo < 20 or d.gap[lo + 1:hi].any():
    return None
  h = (heading[lo:hi] - heading[lo]) * side
  e = int(np.argmax(h - np.minimum.accumulate(h) if late else h))      # late: a turn the other way can lie before it
  b = int(np.argmin(h[:e + 1]))
  turned = h[e] - h[b]
  if turned < 50.:
    return None
  return lo + b + int(np.argmax(h[b:e + 1] - h[b] > 10.)), lo + b + int(np.argmax(h[b:e + 1] - h[b] > .9 * turned)), turned


def find_turns(d):
  """Every navigation left/right turn (xTurnInfo 1 / 2) the car really made."""
  info, dist, v, c, dt = d["info"], d["dist"], d["v"], d["c"], d.dt
  heading = np.degrees(np.cumsum(c * v * dt))      # curvature > 0 = right on this car
  latch, lat, pressed = d["latch"], d["lat"] > 0, d["pressed"] > 0
  target = float(d.params.get("EquinoxAtcTurnSpeed") or 0)
  new = (np.diff(info, prepend=info[0]) != 0) | (np.diff(dist, prepend=dist[0]) > 30.) | d.gap
  edge = np.r_[0, np.flatnonzero(new), len(info)]
  points = []                                      # (nearest to the turn point, side)
  for x, y in zip(edge[:-1], edge[1:], strict=True):
    if y - x >= 10 and info[x] in (1, 2) and dist[x:y].min() <= 20.:
      points.append((x + int(np.argmin(np.abs(dist[x:y]))), -1 if info[x] == 1 else 1))
  at = lambda k, m: min(int(np.searchsorted(d.dist, d.dist[k] + m)), len(v) - 1)

  corners, missed, last, last_side, last_end = [], [], -99., 0, 0
  for k, side in points:
    if d.t[k] - last < 6.:
      continue
    got = _corner(d, heading, side, at(k, -60.), at(k, 45.))
    if not got or v[got[0]:got[1] + 1].max() < .5 or (corners and side == last_side and got[0] < last_end):     # two instructions, one corner
      missed.append((k, side))
      continue
    last, last_side, last_end = d.t[k], side, got[1]
    corners.append((*got, side, at(k, -60.)))
  # Second look, for what the first one leaves out: the phone can be past the point well before the corner (00000051 on 2026-12-26: 65 and
  # 55 m), and the next corner can follow at once. The driver's blinker says that it is this turn.
  for k, side in missed:
    lo = max([at(k, -60.)] + [z for _, z, _, s, _ in corners if s == side and z <= at(k, LATE_POINT_M)])
    got = _corner(d, heading, side, lo, at(k, LATE_POINT_M + 45.), late=True)
    if not got or got[0] > at(k, LATE_POINT_M) or v[got[0]:got[1] + 1].max() < .5 or not (d["lb"] if side < 0 else d["rb"])[max(lo, got[0] - 50):got[1]].any():
      continue
    # less than 10 m of straight road between them is one long corner
    if not any(d.dist[a] - 10. <= d.dist[got[1]] and d.dist[got[0]] <= d.dist[z] + 10. for a, z, _, s, _ in corners if s == side) and \
       not any(a <= got[1] and got[0] <= z for a, z, *_ in corners):
      corners.append((*got, side, lo))

  out = []
  for a, z, turned, side, lo in sorted(corners):
    step = c[a:z + 1] * side * v[a:z + 1] * dt[a:z + 1]
    free = lat[a:z + 1] & ~pressed[a:z + 1]
    on = [(p + lo, q + lo) for p, q in runs(latch[lo:z + 1] == (1 if side < 0 else 2)) if p + lo <= a + 5 and q + lo > a]
    out.append({
      "t": float(d.t[a]), "end": float(d.t[z]), "side": "left" if side < 0 else "right", "angle": round(float(turned)),
      "lead": round(float(d.t[a] - d.t[on[0][0]]), 1) if on else None,       # the signal came on this long before the turn
      "speed": round(float(v[a] * 3.6), 1), "target": target, "auto": round(float(np.clip(step[free].sum() / max(step.sum(), 1e-4), 0, 1)), 2),
      "blinker": bool((d["lb"] if side < 0 else d["rb"])[lo:a + 25].any()), "lat_share": round(float(lat[a:z + 1].mean()), 2),
    })
  for q in out:
    # a turn without the blinker or with steering off was the driver's own: shown, not scored
    q["scored"] = q["blinker"] and q["lat_share"] > .2 and target > 0
    q["ok_signal"] = q["lead"] is not None and q["lead"] >= 1.
    q["ok_speed"] = q["speed"] <= target + 5.
    q["score"] = round(100. * (.4 * q["ok_signal"] + .3 * q["ok_speed"] + .3 * q["auto"]))
  return out


# *** raw numbers per window ***

def measure(d):
  """(windows, samples). samples hold what each metric is made of, to place the lost points in time."""
  t, dt, v, a = d.t, d.dt, d["v"], smooth(d["a"], 15)
  lat, long, pressed, brake, gas = (d[k] > 0 for k in ("lat", "long", "pressed", "brake", "gas"))
  c, dc = d["c"], d["dc"]
  clean = ~near(d.gap, 50)
  hands_off = lat & ~near(pressed, 50) & clean

  steering = hands_off & (v > 4.)
  err = (np.interp(t - .3, t, dc) - c) * v * v           # the car follows the plan about 0.3 s later
  lat_jerk = np.gradient(smooth(c * v * v, 15), DT)
  straight = hands_off & (np.abs(c) < 1 / 400) & (v > 6.) & (d["lp1"] > .6) & (d["lp2"] > .6) & (d["lc_state"] == 0)
  offset = smooth((d["ly1"] + d["ly2"]) / 2, 25)
  pedal = long & ~near(gas | brake, 50) & (v > 1.5) & clean
  jerk = np.gradient(a, DT)

  long_before = np.r_[np.zeros(25, bool), long[:-25]]    # pressing the brake switches it off: look half a second back
  events = {}
  i = rise(brake)
  events["brake"] = i[long_before[i] & (v[i] > 2.)]
  i = rise(gas)
  events["gas"] = i[long_before[i] & (v[i] > 2.)]
  i = rise(near(pressed, 25) & lat)
  events["steer"] = i[(v[i] > 4.) & (d["lb"][i] <= 0) & (d["rb"][i] <= 0)]

  moving = np.cumsum(dt * (v > 1.))
  window = (moving // WINDOW).astype(int)
  if window[-1] > 0 and moving[-1] - window[-1] * WINDOW < MIN_WINDOW:
    window[window == window[-1]] -= 1                    # a short rest belongs to the window before it
  square = {"track": (err ** 2, steering), "latjerk": (lat_jerk ** 2, steering), "jerk": (jerk ** 2, pedal),
            "harsh": ((np.abs(jerk) > 1.5) * 100., pedal)}
  rows = []
  for w in range(window[-1] + 1):
    lo, hi = np.searchsorted(window, [w, w + 1])
    q = slice(lo, hi)
    sec, total = float((dt * (v > 1.))[q].sum()), float(dt[q].sum())
    if sec < MIN_WINDOW:
      continue
    km = float((v * dt)[q].sum()) / 1e3
    long_km, lat_km = float((v * dt)[q][long[q]].sum()) / 1e3, float((v * dt)[q][lat[q]].sum()) / 1e3
    x = dict.fromkeys(NAMES, np.nan)
    for k, (s, use) in square.items():
      if use[q].sum() > 500:
        x[k] = float(s[q][use[q]].mean())
    for k in ("track", "latjerk", "jerk"):
      x[k] = float(np.sqrt(x[k]))
    if straight[q].sum() > 500:
      x["center"] = float(np.std(offset[q][straight[q]]))
    for k, dist in (("brake", long_km), ("gas", long_km), ("steer", lat_km)):
      if dist > .15:
        x[k] = ((events[k] >= lo) & (events[k] < hi)).sum() / dist
    rows.append({"lo": int(lo), "hi": int(hi), "sec": sec, "speed": km / max(total, 1.) * 3600., "stop": 1. - sec / max(total, 1.),
                 "x": [x[k] for k in NAMES]})

  following = (d["lead"] > 0) & (v > 5.) & long
  safety = {"hard": rise((a < HARD_BRAKE) & clean), "close": following & (d["lead_d"] < CLOSE_GAP * v), "following": following,
            "fault": np.array([p for p, _ in faults(d)], int)}
  return rows, {"square": square, "events": events, "straight": straight, "offset": offset, "a": a, "safety": safety}


# *** points ***

class Baseline:
  def __init__(self, path=BASELINE):
    with np.load(path) as z:
      self.traffic, self.x = z["traffic"], z["x"]

  @staticmethod
  def axes(speed, stop):
    return np.array([np.log(max(speed, 3.)) / .35, stop / .15])

  def quantiles(self, row):
    """5 / 50 / 95 % of every metric over the reference windows in the most similar traffic."""
    far = np.linalg.norm(self.traffic - self.axes(row["speed"], row["stop"]), axis=1)
    return np.nanpercentile(self.x[np.argsort(far)[:NEIGHBOURS]], [5, 50, 95], axis=0)

  def points(self, row):
    out = []
    for x, (best, usual, worst) in zip(row["x"], self.quantiles(row).T, strict=True):
      usual = max(usual, best + 1e-6)
      worst = max(worst, usual + 1e-6)
      out.append(np.nan if np.isnan(x) else float(np.interp(x, [best, usual, worst, worst + (worst - usual) * 1.33], [100, 70, 40, 0])))
    return np.array(out)


def combine(points, sec, turns, safety):
  """{part: (points, weight)}, the total, and the weight every window metric had in it (windows x metrics)."""
  parts, share = {}, np.zeros_like(points)
  for key, (_, weight, metrics) in PARTS.items():
    cols = [NAMES.index(k) for k in metrics if (~np.isnan(points[:, NAMES.index(k)])).any()] if len(points) else []
    if not cols:
      continue
    for i in cols:
      s = np.where(np.isnan(points[:, i]), 0., sec)
      share[:, i] = s / s.sum() / len(cols)
    parts[key] = (float(np.nansum(points[:, cols] * share[:, cols])), weight)
  if turns:
    parts["atc"] = (float(np.mean([q["score"] for q in turns])), 20. * min(1., len(turns) / FULL_ATC_TURNS))
  if safety is not None:
    parts["safety"] = (safety, 10.)
  weight = sum(w for _, w in parts.values())
  total = sum(p * w for p, w in parts.values()) / weight
  for key, (_, _, metrics) in PARTS.items():
    if key in parts:
      for k in metrics:
        share[:, NAMES.index(k)] *= parts[key][1] / weight
  return parts, total, share, weight


def safety_loss(d, s):
  """[(index, points of the safety part, what)] before the 0 floor."""
  per10 = 10. / max(d.km, SAFETY_KM)
  out = [(int(i), HARD_BRAKE_COST * per10, "급감속") for i in s["hard"]] + [(int(i), FAULT_COST * per10, "조향 오류") for i in s["fault"]]
  n = max(s["following"].sum(), 1)
  if n * DT > 30.:
    out += [((p + q) // 2, CLOSE_COST * 100. * (q - p) / n, "앞차와 너무 가까움") for p, q in runs(s["close"])]
  return out


def score(d, base):
  """Everything the screen shows about one drive."""
  rows, raw = measure(d)
  turns = find_turns(d)
  if not rows:
    return None
  points = np.array([base.points(r) for r in rows])
  sec = np.array([r["sec"] for r in rows])
  counted = [q for q in turns if q["scored"]]
  loss = safety_loss(d, raw["safety"])
  lost = sum(x[1] for x in loss)
  safety = max(0., 100. - lost)
  parts, total, share, weight = combine(points, sec, counted, safety)

  # error margin: the same drive drawn again from its own windows and turns, 80% range
  rng = np.random.default_rng(0)
  draws = []
  if len(rows) >= 3:
    for _ in range(200):
      i = rng.integers(0, len(rows), len(rows))
      q = [counted[j] for j in rng.integers(0, len(counted), len(counted))] if counted else []
      draws.append(combine(points[i], sec[i], q, safety)[1])
  margin = float(np.diff(np.percentile(draws, [10, 90]))[0] / 2) if draws else None

  # every point below 100 goes to a moment
  bits = []          # (index, points of the total, part, label)
  part_of = {k: p for p, (_, _, m) in PARTS.items() for k in m}
  chunk = int(CHUNK / DT)
  for w, r in enumerate(rows):
    for m, k in enumerate(NAMES):
      cost = (100. - points[w, m]) * share[w, m] if not np.isnan(points[w, m]) else 0.
      if cost <= 0.:
        continue
      if k in raw["events"]:
        ev = [i for i in raw["events"][k] if r["lo"] <= i < r["hi"]]
        bits += [(int(i), cost / len(ev), part_of[k], METRICS[k][1]) for i in ev]
        continue
      if k == "center":
        use = raw["straight"][r["lo"]:r["hi"]]
        x = raw["offset"][r["lo"]:r["hi"]]
        x = np.where(use, (x - x[use].mean()) ** 2, 0.)
      else:
        x, use = raw["square"][k]
        x = np.where(use[r["lo"]:r["hi"]], x[r["lo"]:r["hi"]], 0.)
      starts = np.arange(0, len(x), chunk)
      s = np.add.reduceat(x, starts)
      if s.sum() > 0:
        bits += [(int(r["lo"] + i + np.argmax(x[i:i + chunk])), cost * y / s.sum(), part_of[k], METRICS[k][1])
                 for i, y in zip(starts, s, strict=True) if y > 0]
  if counted:
    each = parts["atc"][1] / weight / len(counted)
    for q in counted:
      if q["score"] < 100:
        why = [x for x, bad in (("회전 신호가 늦거나 없음", not q["ok_signal"]), ("진입 속도가 높음", not q["ok_speed"]),
                                ("핸들을 도와줌", q["auto"] < .8)) if bad] or ["핸들을 조금 도와줌"]
        name = "좌회전" if q["side"] == "left" else "우회전"
        bits.append((int(np.searchsorted(d.t, q["t"])), (100. - q["score"]) * each, "atc", f"{name}: " + ", ".join(why)))
  if lost > 0:
    scale = (100. - safety) / lost * parts["safety"][1] / weight
    bits += [(i, x * scale, "safety", what) for i, x, what in loss]

  return {
    "route": d.route, "label": d.label(), "start": d.start, "km": round(d.km, 1), "minutes": round(float(d.dt.sum()) / 60., 1),
    "git": d.git[:9], "segments": len(d.segments), "engaged": round(float((d["v"] * d.dt)[d["lat"] > 0].sum()) / max(d.dist[-1], 1.), 2),
    "total": round(total, 1), "margin": None if margin is None else round(margin, 1), "speed": round(d.km / max(float(d.dt.sum()), 1.) * 3600., 1),
    "parts": {k: {"points": round(p, 1), "weight": round(100. * w / weight, 1)} for k, (p, w) in parts.items()},
    "metrics": {k: round(float(np.average(np.array([r["x"][i] for r in rows])[ok], weights=sec[ok])), 3)
                for i, k in enumerate(NAMES) if (ok := ~np.isnan(points[:, i])).any()},
    "turns": turns, "scenes": scenes(d, bits),
    "windows": [{"t0": float(d.t[r["lo"]]), "t1": float(d.t[r["hi"] - 1])} for r in rows],
    "check": round(100. - sum(b[1] for b in bits), 1),
  }


def scenes(d, bits, count=10):
  """The moments that cost the most: losses within a few seconds of each other are one scene."""
  bits = sorted(bits, key=lambda b: -b[1])
  out = []
  t = d.t
  for i, cost, part, label in bits:
    for s in out:
      if abs(t[i] - s["t"]) < 5.:
        s["points"] += cost
        s["why"][label] = s["why"].get(label, 0.) + cost
        break
    else:
      if len(out) < 60:
        out.append({"t": float(t[i]), "points": cost, "part": part, "why": {label: cost}})
  out = sorted(out, key=lambda s: -s["points"])[:count]
  for s in out:
    s["points"] = round(s["points"], 2)
    s["why"] = [k for k, x in sorted(s["why"].items(), key=lambda x: -x[1]) if x > .15 * s["points"]][:3]
  return out


# *** every drive ***

def _stamp(route, segments):
  return [VERSION, INGEST_VERSION, os.path.getmtime(BASELINE) if os.path.exists(BASELINE) else 0, len(segments),
          max(os.path.getmtime(seg_path(f"{route}--{n}")) for n in segments)]


def result_path(route):
  return os.path.join(CACHE, "score", route + ".json")


def _score_job(job):
  route, segments = job
  stamp = _stamp(route, segments)
  d = Drive(route, segments)
  r = None
  if d.ok:
    r = score(d, Baseline()) if d.km >= MIN_KM else None
    r = r or {"route": route, "label": d.label(), "start": d.start, "km": round(d.km, 1), "git": d.git[:9], "total": None}
    r["t0"], r["events"] = float(d.t[0]), detect(d, r.get("turns") or find_turns(d))
  os.makedirs(os.path.dirname(result_path(route)), exist_ok=True)
  tmp = f"{result_path(route)}.{os.getpid()}"
  with open(tmp, "w", encoding="utf8") as f:
    json.dump({"stamp": stamp, "result": r}, f, ensure_ascii=False)
  os.replace(tmp, result_path(route))
  return r


def score_all(processes=5):
  out, jobs = [], []
  for route, segments in available().items():
    try:
      with open(result_path(route), encoding="utf8") as f:
        saved = json.load(f)
      if saved["stamp"] == _stamp(route, segments):
        out.append(saved["result"])
        continue
    except (OSError, ValueError, KeyError):
      pass
    jobs.append((route, segments))
  jobs.sort(key=lambda j: -len(j[1]))
  if jobs:
    with Pool(min(processes, len(jobs)), initializer=low_priority) as pool:
      out += pool.map(_score_job, jobs, chunksize=1)
  return sorted((r for r in out if r), key=lambda r: r["route"], reverse=True)


def _measure_job(job):
  d = Drive(*job)
  if not d.ok or d.km < MIN_KM or not d.start:
    return []
  day = time.strftime("%Y-%m-%d", time.localtime(d.start))
  return measure(d)[0] if REFERENCE_DAYS[0] <= day <= REFERENCE_DAYS[1] else []


def make_baseline():
  with Pool(5, initializer=low_priority) as pool:
    rows = [r for x in pool.map(_measure_job, available().items(), chunksize=1) for r in x]
  np.savez_compressed(BASELINE, traffic=np.array([Baseline.axes(r["speed"], r["stop"]) for r in rows]), x=np.array([r["x"] for r in rows]))
  print(f"baseline from {len(rows)} windows, {REFERENCE_DAYS[0]} to {REFERENCE_DAYS[1]}")


def main():
  if "--baseline" in sys.argv:
    make_baseline()
  start = time.monotonic()
  results = score_all()
  print(f"{len(results)} drives in {time.monotonic() - start:.1f} s")
  print("start             drive       km km/h | total  +- | " + " ".join(f"{k:>7}" for k in PARTS) + " | turns  sum check")
  for r in results:
    if r["total"] is None:
      continue
    cells = " ".join(f"{r['parts'][k]['points']:7.0f}" if k in r["parts"] else "      -" for k in PARTS)
    print(f"{r['label']:<17} {r['route'][:8]} {r['km']:6.1f} {r['speed']:4.0f} | {r['total']:5.1f} {r['margin'] or 0:4.1f} | {cells} | "
          f"{sum(q['scored'] for q in r['turns'])}/{len(r['turns'])}  {r['check']:.1f}")


if __name__ == "__main__":
  main()
