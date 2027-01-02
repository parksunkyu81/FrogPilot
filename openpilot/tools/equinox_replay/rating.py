#!/usr/bin/env python3
"""The driver's own rating of a drive, 1 to 5 stars given on the comma 3 in P, next to what the log shows of that drive.

  python rating.py              every rated drive, and what it had more of than well rated or usual drives
  python rating.py --fetch      take the ratings from the comma 3 first (reads only, not while it drives)

The comma 3 keeps them in /data/log/equinox/ratings.jsonl (equinox_drive_rating.py), this PC in rlogs/ratings.jsonl. The comparison is for the
window and for the AI (fix.py, why.py, the skill equinox-auto-analyze): where to look first, never a proof. A drive without a rating is
not rated, and is never counted as a bad one.
"""
import json
import os
import subprocess
import sys
import threading
from multiprocessing import Pool

import numpy as np

import device
import events
from config import CACHE, RLOGS
from drive import CLOCK_SET, Drive, available
from ingest import DT, VERSION as INGEST_VERSION, low_priority, seg_path


VERSION = 1
RATINGS = "ratings.jsonl"
SHARED = os.path.join(RLOGS, RATINGS)          # kept by the tool in equinox-custom: only read here
PATH = os.path.join(CACHE, RATINGS)
DIR = os.path.join(CACHE, "rating")
RESULT = os.path.join(DIR, "compare.json")
PROCESSES = 5

LOW, HIGH = 2, 4                # stars: up to LOW is a bad drive, from HIGH on a good one
WENT_ON_KM = 1.                # rated at a stop on the way, and driven on this much further
MIN_KM = 2.                    # a shorter drive is compared with nothing
FEW = 3                        # well rated drives it takes to compare with them
NEAR, NEAREST = 1.6, 15        # drives this many times as fast or slow on average are other traffic; the most like it of these
MORE, MORE_TIMES = 1.5, 2.     # so many times as often as usual, and at least so many times more in the drive, is worth a look
ENOUGH = 5                     # bad and good drives, each, before the ratings say something by themselves

CURVE = 1 / 250.               # [1/m]
LAUNCH_V, LAUNCH_GAS, LAUNCH_S = 30. / 3.6, 10. / 3.6, 12.      # [m/s], [m/s], [s] a launch ends; gas above this speed is more than getting the car to roll

#        id        what, times in 10 km                             where to look in the code
INDICATORS = {
  "brake":  ("브레이크 밟음 (크루즈 중)", ("equinox_engine_brake.py", "equinox_follow_gap.py", "equinox_longitudinal_planner.py")),
  "gas":    ("가스 밟음 (크루즈 중)", ("equinox_pedal_level.py", "equinox_catch_up.py", "equinox_pedal_resume.py")),
  "launch": ("출발하면서 가스를 더 밟음", ("equinox_launch.py", "equinox_stop_accel_boost.py")),
  "steer":  ("곧은 길에서 핸들 잡음", ("equinox_steer_cutoff.py", "equinox_lateral.py")),
  "curve":  ("굽은 길·회전에서 핸들 잡음", ("equinox_corner.py", "equinox_turn_help.py", "equinox_desire.py")),
  "jerk":   ("가감속이 급함", ("equinox_pedal_level.py", "equinox_pedal_resume.py")),
  "sway":   ("길에서 벗어나거나 흔들림", ("equinox_lateral.py", "latcontrol_torque.py")),
  "danger": ("급감속·앞차와 가까움", ("equinox_follow_gap.py", "equinox_engine_brake.py")),
  "atc":    ("ATC 회전 불합격", ("equinox_auto_turn_control.py", "equinox_desire.py", "equinox_atc.py")),
  "mark":   ("이상하다고 표시함", ()),
}


# *** the ratings ***

def parse(lines):
  """{route: {"route", "stars", "time", "km"}}, the last line of a route counts. stars 0: taken back. A line that is cut off is left out."""
  found = {}
  for line in lines:
    try:
      d = json.loads(line)
      stars = d["stars"]
      if isinstance(d["route"], str) and type(stars) is int and 0 <= stars <= 5:
        found[d["route"]] = {"route": d["route"], "stars": stars, "time": d["time"] + 0, "km": d["km"] + 0}
    except (ValueError, KeyError, TypeError):
      continue
  return found


def merge(here, there):
  """What the PC has and what the comma 3 has now. The comma 3's word counts; what it no longer has is kept."""
  return {**here, **there}


def dump(found):
  return "".join(json.dumps(found[route]) + "\n" for route in sorted(found))


def of_drive(found, route, km=None):
  """The rating of a drive, or None: not rated. km: how long the drive was in the end.
  part: it was given on the way, and is about the first km of the drive only."""
  d = found.get(route)
  if d is None or d["stars"] == 0:
    return None
  return {"stars": d["stars"], "time": d["time"], "km": d["km"], "part": km is not None and km - d["km"] >= WENT_ON_KM}


def read():
  """{route: rating}, those taken back too."""
  found = {}
  for path in (SHARED, PATH):
    try:
      with open(path, encoding="utf8") as f:
        found = merge(found, parse(f))
    except OSError:
      continue
  return found


_fetching = threading.Lock()


def fetch(host):
  """Takes them from the comma 3. True: something is new. Without an answer everything stays as it is."""
  cmd = f'[ "$(cat /data/params/d/IsOnroad 2>/dev/null)" = 1 ] || cat /data/log/equinox/{RATINGS} 2>/dev/null; true'
  try:
    text = subprocess.run([*device.ssh(host), cmd], stdin=subprocess.DEVNULL, capture_output=True, timeout=30, check=True, creationflags=device.NO_WINDOW).stdout
  except (OSError, subprocess.SubprocessError, device.DeviceError):
    return False
  with _fetching:
    here = read()
    found = merge(here, parse(text.decode("utf8", "replace").splitlines()))
    if found == here:
      return False
    os.makedirs(os.path.dirname(PATH), exist_ok=True)
    with open(PATH + ".tmp", "w", encoding="utf8") as f:
      f.write(dump(found))
    os.replace(PATH + ".tmp", PATH)
  return True


def stars(route, km=None, found=None):
  """{"stars", "time", "km", "part"} or None: not rated. time: None when the comma 3's clock was wrong."""
  d = of_drive(read() if found is None else found, route, km)
  return d and {**d, "time": d["time"] if d["time"] > CLOCK_SET else None}


# *** what the log shows ***

def measure(d, problems=()):
  """{indicator: how often} in one drive, without the turns. problems: what events.detect() found."""
  v, long, lat, brake, gas, pressed = (d[k] for k in ("v", "long", "lat", "brake", "gas", "pressed"))
  long, lat, brake, gas, pressed = long > 0, lat > 0, brake > 0, gas > 0, pressed > 0
  rise = lambda b: [p for p, _ in events.runs(b)]
  n = lambda seconds: int(round(seconds / DT))
  before = np.r_[np.zeros(n(.5), bool), long[:-n(.5)]] if len(long) > n(.5) else np.zeros(len(long), bool)      # the pedal switches it off

  launch, launches = np.zeros(len(v), bool), 0
  for _, q in events.runs(v < .3):
    e = min(len(v), q + n(LAUNCH_S))
    fast = np.flatnonzero(v[q:e] > LAUNCH_V)
    e = q + int(fast[0]) if len(fast) else e
    launch[q:e] = True
    launches += bool((gas[q:e] & (v[q:e] > LAUNCH_GAS)).any() and long[q:min(len(v), e + n(5.))].any() and not d.gap[q:e].any())

  blinker = events.around((d["lb"] > 0) | (d["rb"] > 0), 2.)
  curve = events.around(np.abs(d["c"]) > CURVE, 1.)
  hands = [i for i in rise(events.around(pressed, .5) & lat) if v[i] > 4. and not blinker[i]]
  count = lambda *kinds: sum(e["kind"] in kinds for e in problems)
  return {"brake": sum(bool(before[i] and v[i] > 2.) for i in rise(brake)), "gas": sum(bool(before[i] and v[i] > 2. and not launch[i]) for i in rise(gas)),
          "launch": launches, "steer": sum(not curve[i] for i in hands), "curve": sum(bool(curve[i]) for i in hands) + count("help"),
          "jerk": count("jerk"), "sway": count("track", "center", "shake"), "danger": count("hard", "close"), "mark": count("mark")}


def _stamp(route, segments, problems):
  return [VERSION, INGEST_VERSION, len(problems), [os.path.getmtime(seg_path(f"{route}--{n}")) for n in segments]]


def _job(item):
  route, segments, problems = item
  path = os.path.join(DIR, route + ".json")
  try:
    stamp = _stamp(route, segments, problems)
    try:
      with open(path, encoding="utf8") as f:
        saved = json.load(f)
      if saved["stamp"] == stamp:
        return route, saved["counts"]
    except (OSError, ValueError, KeyError):
      pass
    d = Drive(route, segments)
    counts = measure(d, problems) if d.ok else None
    os.makedirs(DIR, exist_ok=True)
    tmp = f"{path}.{os.getpid()}"
    with open(tmp, "w", encoding="utf8") as f:
      json.dump({"stamp": stamp, "counts": counts}, f)
    os.replace(tmp, path)
    return route, counts
  except Exception:            # one unreadable drive must not take the others along
    return route, None


# *** against other drives ***

def compare(mine, others):
  """mine, others: {"km", "speed", "stars", "counts"}. {"basis": "good" or "usual", "n", "rows": [{id, name, value, usual, more}]} or None.
  Against the well rated drives in like traffic, or while there are too few of them against all drives in like traffic."""
  if mine["km"] < MIN_KM or not mine["counts"]:
    return None
  apart = lambda o: abs(np.log(max(o["speed"], 1.) / max(mine["speed"], 1.)))
  like = sorted((o for o in others if o["km"] >= MIN_KM and o["counts"] and apart(o) <= np.log(NEAR)), key=apart)
  good = [o for o in like if o["stars"] >= HIGH]
  basis, group = ("good", good) if len(good) >= FEW else ("usual", like)
  group = group[:NEAREST]
  if len(group) < FEW:
    return None
  rows = []
  for k, (name, _) in INDICATORS.items():
    known = [10. * o["counts"][k] / o["km"] for o in group if o["counts"].get(k) is not None]
    if mine["counts"].get(k) is None or len(known) < FEW:
      continue
    value, usual = 10. * mine["counts"][k] / mine["km"], float(np.median(known))
    more = value > MORE * usual and (value - usual) * mine["km"] / 10. >= MORE_TIMES
    rows.append({"id": k, "name": name, "value": round(value, 1), "usual": round(usual, 1), "more": bool(more)})
  return {"basis": basis, "n": len(group), "rows": rows}


def work(results, atc, progress=lambda done, total: None):
  """results: score.score_all(). atc: {route: judge.summary()}. {route: rating with "compare"} of the rated drives; kept for the AI."""
  found, segments = read(), available()
  rated = {r["route"]: s for r in results if (s := stars(r["route"], r["km"], found))}
  out = {}
  if rated:
    jobs = [(r["route"], segments[r["route"]], r.get("events") or []) for r in results if r["route"] in segments and (r["km"] >= MIN_KM or r["route"] in rated)]
    counts = {}
    with Pool(PROCESSES, initializer=low_priority) as pool:
      for i, (route, c) in enumerate(pool.imap_unordered(_job, jobs, chunksize=4), 1):
        counts[route] = c
        progress(i, len(jobs))
    drives = {}
    for r in results:
      c, a = counts.get(r["route"]), atc.get(r["route"])
      if c:
        c = {**c, "atc": sum(q["car"]["verdict"] == "fail" for q in a["turns"]) if a else None}
      drives[r["route"]] = {"km": r["km"], "speed": r.get("speed") or 0., "stars": rated.get(r["route"], {}).get("stars", 0), "counts": c}
    for route, s in rated.items():
      out[route] = {**s, "drive_km": drives[route]["km"], "compare": compare(drives[route], [d for k, d in drives.items() if k != route])}
  os.makedirs(DIR, exist_ok=True)
  with open(RESULT + ".tmp", "w", encoding="utf8") as f:
    json.dump(out, f, ensure_ascii=False)
  os.replace(RESULT + ".tmp", RESULT)
  return out


def last():
  """What work() found last, with the stars as they are now."""
  try:
    with open(RESULT, encoding="utf8") as f:
      kept = json.load(f)
  except (OSError, ValueError):
    kept = {}
  found, out = read(), {}
  for route in found:
    k = kept.get(route, {})
    if s := stars(route, k.get("drive_km"), found):
      out[route] = {**s, "compare": k.get("compare")}
  return out


# *** for the AI ***

def words(s):
  """One rated drive in a line."""
  out = f"별 {s['stars']}개" + (f" (주행 도중 {s['km']:.1f}km에서 매긴 것)" if s["part"] else "")
  c = s.get("compare")
  if not c:
    return out + ". 비교할 주행이 모자람"
  more = [f"{r['name']} 10km에 {r['value']:.1f}번(비교 {r['usual']:.1f}번)" for r in c["rows"] if r["more"]]
  who = "평가가 좋은 주행" if c["basis"] == "good" else "비슷한 속도의 주행"
  return out + f". {who} {c['n']}개보다 많았던 것: " + (", ".join(more) if more else "없음")


def strength(rated):
  low, high = sum(s["stars"] <= LOW for s in rated.values()), sum(s["stars"] >= HIGH for s in rated.values())
  return f"지금까지 평가한 주행 {len(rated)}개 (낮음 {low}, 높음 {high}). " + \
         ("아직 적어서 약한 근거다." if min(low, high) < ENOUGH else "그래도 평가는 도로와 기분에 따라 달라진다.")


def brief(routes, rated=None):
  """Lines for the text to the AI, none when no drive of these is rated."""
  rated = last() if rated is None else rated
  routes = list(dict.fromkeys(routes))
  mine = [r for r in routes if r in rated]
  if not mine:
    return []
  rest = [r[:8] for r in routes if r not in rated]
  return ["## 운전자 평가 (주행이 끝난 뒤 P에서 매긴 만족도, 별 5개가 만점)", *(f"- 주행 {r[:8]}: {words(rated[r])}" for r in mine),
          *([f"- 평가하지 않은 주행: {', '.join(rest)}. 나쁘다는 뜻이 아니다."] if rest else []),
          "- " + strength(rated) + " 평가는 어디를 먼저 볼지 정하는 참고다. 평가만으로 값을 바꾸지 않는다. 원인은 로그의 값으로 확인한다.", ""]


def main():
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  if "--fetch" in sys.argv[1:]:
    at = device.find()
    if not at:
      sys.exit("콤마3를 찾지 못했습니다.")
    if at["driving"]:
      sys.exit("주행 중입니다. 시동을 끈 뒤에 다시 하세요.")
    print("새 평가를 받았습니다." if fetch(at["host"]) else "새 평가가 없습니다.")
  import judge
  import score
  results = score.score_all()
  atc = {r: a for r, s in available().items() if judge.ready(r, s) and (a := judge.summary(r, s))}
  rated, by = work(results, atc), {r["route"]: r for r in results}
  print(strength(rated) if rated else "평가한 주행이 없습니다.")
  for route, s in sorted(rated.items(), key=lambda x: (x[1]["stars"], x[0])):
    r = by[route]
    print(f"\n{r['label']}  {route}  {r['km']:.1f}km  품질 점수 {r['total'] if r['total'] is not None else '-'}\n  {words(s)}")
    if s["compare"]:
      print("  " + " | ".join(f"{x['name']} {x['value']:.1f}/{x['usual']:.1f}" for x in s["compare"]["rows"]))
      for x in s["compare"]["rows"]:
        if x["more"] and INDICATORS[x["id"]][1]:
          print(f"  볼 곳: {x['name']} → " + ", ".join(INDICATORS[x["id"]][1]))
    for m in sorted((e for e in r.get("events") or [] if e["level"] > 1 or e["kind"] == "mark"), key=lambda e: (e["kind"] != "mark", e["t"]))[:12]:
      print(f"  장면 {m['t']:.1f}: {m['kind']} {m['text']}")
  without = [r for r in results if r["route"] not in rated]
  print(f"\n평가하지 않은 주행 {len(without)}개 (낮은 점수로 보지 않는다)")


if __name__ == "__main__":
  main()
