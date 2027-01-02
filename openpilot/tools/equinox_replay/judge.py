#!/usr/bin/env python3
"""Pass or fail for every navigation turn of a drive (docs/equinox/pc_replay_design.md in equinox-custom, section 4).

  python judge.py [start of a route name]     the drives, with the code they ran and with the working folder

Three answers are judged the same way: what the car did, what the code of that day gives on this PC, and what the working folder gives.
The way the car really drove is the same in all three, so another code is judged on "what it would have said here".
"""
import hashlib
import json
import os
import sys
import time
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import carcode
import ingest
from atc_inputs import DIR as INPUT_DIR
from atc_inputs import VERSION as INPUT_VERSION
from atc_inputs import path as input_path
from atc_replay import MODEL, SETTINGS, C, M, N, P, S, agreement, instructions, run
from atc_inputs import Inputs
from config import CACHE
from drive import Drive, available
from score import find_turns, runs

VERSION = 8
DIR = os.path.join(CACHE, "judge")
LEAD_S = 1.               # signal on this long before the car starts to turn
OFF_S = 3.                # signal off this long after the turn at the latest
OVER_KPH = 5.
HEARD_S, HEARD_M = 3., 150.
DOWNHILL = np.radians(-1.5)
LOST_S, SAME_POINT_M = 5., 15.              # an instruction lost for less than this (equinox_atc.REARM_S) and back at the same point is the same one
PROMPT_TURN = 2, 3            # equinoxPlan.equinoxAtcPromptKind: a turn, a turn at a remembered corner
PROCESSES = 3              # a long drive takes about 0.5 GB
MATCH = {"latch": 99., "cap": 98.}          # below it a drive's verdicts are marked "재생 정확도 낮음"
SHIFT_S, SHIFT_M = .2, 5.                   # a smaller change between two codes is not listed
ITEMS = {"signal": "회전 신호", "hold": "신호 유지", "end": "신호 끝", "speed": "감속", "prompt": "안내"}
VERDICTS = {"pass": "합격", "fail": "불합격", "driver": "운전자가 직접 함", "unknown": "판정 못 함"}
RULES = {
  "signal": f"깜빡이를 켠 내비 회전에서 회전 신호가 차가 10° 돌기 {LEAD_S:.0f}초 전까지 안 켜짐",
  "hold":   "도는 중에 회전 신호가 꺼짐. 운전자가 취소한 것은 뺌",
  "end":    f"회전이 끝나고 {OFF_S:.0f}초 넘게 회전 신호가 남음",
  "speed":  f"크루즈가 켜져 있는데 목표 속도보다 {OVER_KPH:.0f}km/h 넘게 빠르게 회전에 들어감. 운전자가 가스를 밟은 것은 뺌",
  "prompt": "회전 안내가 정확히 한 번, 맞는 방향으로 나오지 않음",
  "ghost":  "내비가 그쪽으로 아무것도 안내하지 않았고 운전자 깜빡이도 없는데 회전 신호가 켜짐",
}
ENDS = {"cancel": "운전자가 반대로 돌려 취소", "inactive": "조향 꺼짐", "blinker off": "운전자가 깜빡이를 끔", "speed": "속도가 높아 취소",
        "distance": "거리가 지나 취소", "wrong way": "반대로 돌아 취소", "done": "회전 완료"}
BY_DRIVER = ("cancel", "inactive", "blinker off")


def logged(x):
  """The car's own answers in the shape run() gives."""
  model = np.nan_to_num(x.model[:, [M["desire"], M["latch"], M["heading"], M["lc_state"], M["by_driver"]]])
  return SimpleNamespace(nav=x.nav[:, [N["cap"], N["target"], N["dist"], N["info"]]], nav_type=x.atc_type, model=model, model_end=x.end, plan=x.plan)


def turn_window(x, q):
  """First and last time of the navigation instruction this turn belongs to, or None. The phone can move on while the car still waits
  at the point, and it can lose an instruction for a while (no turn, or 9999 m) and come back to it: that is one instruction."""
  side = 1 if q["side"] == "left" else 2
  info, dist, best = x.nav[:, N["info"]], x.nav[:, N["dist"]], None
  parts = instructions(info, dist)
  for k, (a, b) in enumerate(parts):
    if info[a] == side and x.nav_t[a] < q["end"] and x.nav_t[b - 1] > q["t"] - 180. and dist[a:b].min() <= 20.:
      gap = abs(x.nav_t[a + int(np.argmin(dist[a:b]))] - q["t"])
      if best is None or gap < best[0]:
        best = gap, k
  if best is None:
    return None
  first, last = parts[best[1]]
  speed = np.interp(x.nav_t, x.car_t, x.car[:, C["v"]])
  way = np.r_[0., np.cumsum(np.maximum(speed[1:], 0.) * np.clip(np.diff(x.nav_t), 0., .5))]
  first += int(np.argmax(dist[first:last] < 9000.))          # 9999 m: the phone has the turn but no distance yet
  for a, b in reversed(parts[:best[1]]):
    if x.nav_t[first] - x.nav_t[b - 1] > LOST_S:
      break
    if info[a] == side and dist[b - 1] < 9000. and abs(dist[b - 1] - (way[first] - way[b - 1]) - dist[first]) <= SAME_POINT_M:
      first = a
  return float(x.nav_t[first]), float(x.nav_t[last - 1])


def heard(x, q):
  """What the navigation said shortly before the turn, when that was no help: the phone was late, or already past the point."""
  k = int(np.searchsorted(x.nav_t, q["t"] - HEARD_S, side="right")) - 1
  if k < 0:
    return ""
  info, dist = int(x.nav[k, N["info"]]), float(x.nav[k, N["dist"]])
  if info == (1 if q["side"] == "left" else 2) and dist < HEARD_M:
    return ""
  what = {1: "좌회전", 2: "우회전", 0: "안내 없음"}.get(info, "다른 안내")
  return f"돌기 {HEARD_S:.0f}초 전 내비는 " + (what if info == 0 else f"{what}, 이미 지난 지점" if dist > 9000. else f"{what} {dist:.0f}m" if dist >= 0. else what)


def judge_turn(x, d, r, car, q, same_code):
  """(verdict, {item: [state, text]}, numbers) for one turn. A state is a verdict, or "none" when there was nothing to judge."""
  t, end, side = q["t"], q["end"], 1 if q["side"] == "left" else 2
  mt, latch = x.model_t, r.model[:, 1]
  near = (mt > t - 15.) & (mt < end + 1.)
  holes = near.sum() < 10 or np.diff(mt[near]).max() > .3 or np.diff(x.nav_t[(x.nav_t > t - 15.) & (x.nav_t < t)], prepend=t - 15.).max() > 1.
  items, numbers = {}, {"side": q["side"], "angle": q["angle"], "lead": None, "off": None, "slow_m": None}

  k0, k1 = np.searchsorted(mt, (t, end))
  on = [(a, b) for a, b in runs(latch == side) if a <= k0 + 2 and b > k0]
  if on:
    a, b = on[0]
    numbers["lead"] = round(float(t - mt[a]), 2)
    numbers["off"] = round(float(mt[min(b, len(mt) - 1)] - end), 2)
    good = numbers["lead"] >= LEAD_S - .06                 # one frame either way
    items["signal"] = ["pass" if good else "fail", f"{max(0., numbers['lead']):.1f}초 전에 켜짐"]
    why = r.model_end[b] if b < len(mt) else "done"
    if b >= k1 or why == "done":
      items["hold"] = ["pass", "도는 동안 켜져 있음"]
    else:
      items["hold"] = ["driver" if why in BY_DRIVER else "fail", ENDS.get(why, "도는 중 꺼짐")]
    late = numbers["off"] > OFF_S
    items["end"] = ["fail" if late else "pass", f"{numbers['off']:.1f}초 뒤 꺼짐" if numbers["off"] > 0 else "회전이 끝날 때 꺼짐"]
  else:
    before = [(a, b) for a, b in runs(latch == side) if b <= k0 and mt[b - 1] > t - 20.]
    why = r.model_end[min(before[-1][1], len(mt) - 1)] if before else ""
    later = [a for a, b in runs(latch == side) if k0 + 2 < a < k1]
    text = f"돌기 전에 꺼짐: {ENDS.get(why, '이유 모름')}" if before else ("돌기 시작한 뒤 켜짐" if later else "켜지지 않음")
    if not before and not later and r.model_end[k0] == "cancel":
      text = "앞에서 취소된 뒤 다시 켜지지 않음"
    items["signal"] = ["driver" if before and why in BY_DRIVER else "fail", text]
    items["hold"] = items["end"] = ["none", "신호가 없었음"]

  if items["signal"][0] == "fail" and (said := heard(x, q)):
    items["signal"][1] += f" ({said})"

  # speed: the car drove once, with its own cap
  target, approach = q["target"], (d.t > t - 5.) & (d.t <= t)
  text = f"{q['speed']:.0f}km/h로 진입 (목표 {target:.0f})"
  navs = (x.nav_t > t - 12.) & (x.nav_t <= t)
  cap = np.where(r.nav[:, 0] > 0, r.nav[:, 0], 250.)
  was = np.where(car.nav[:, 0] > 0, car.nav[:, 0], 250.)
  speed_then = np.interp(x.nav_t, x.car_t, x.car[:, C["v"]]) * 3.6
  shared = np.minimum(np.abs(cap - was), np.abs(np.minimum(cap, speed_then + 10.) - np.minimum(was, speed_then + 10.)))
  if q["speed"] <= target + OVER_KPH:
    items["speed"] = ["pass", text]
  elif (d["gas"][approach] > 0).any():
    items["speed"] = ["driver", text + ", 운전자가 가스를 밟음"]
  elif (d["long"][approach] > 0).mean() < .5:
    items["speed"] = ["driver", text + ", 크루즈 꺼짐"]
  else:
    pitch = x.state[(mt > t - 6.) & (mt <= t), S["pitch"]]
    items["speed"] = ["fail", text + (", 내리막" if len(pitch) and pitch.mean() < DOWNHILL else "")]
  if not same_code and navs.any() and shared[navs].max() > 3.:
    items["speed"] = ["unknown", "속도 상한이 차와 달라, 실제 속도로 판정할 수 없음"]
  window = turn_window(x, q)
  if window:
    w = (x.nav_t >= window[0]) & (x.nav_t <= t)
    slow = np.flatnonzero(w & (cap < speed_then))
    if len(slow):
      numbers["slow_m"] = round(float(x.nav[slow[0], N["dist"]]))

  # prompt
    side_now, kind, pt = r.plan[:, P["prompt"]].astype(int), r.plan[:, P["kind"]].astype(int), x.plan_t
    shown = np.where(np.isin(kind, PROMPT_TURN), side_now, 0)
    rise = np.flatnonzero((shown > 0) & (shown != np.r_[0, shown[:-1]]))
    said = [int(shown[i]) for i in rise if window[0] <= pt[i] <= min(window[1], end)]          # the next turn's prompt can follow at once
    numbers["prompts"] = len(said)
    if any(s != side for s in said):
      items["prompt"] = ["fail", "반대 방향으로 안내"]
    else:
      items["prompt"] = ["pass" if len(said) == 1 else "fail", {0: "안내 없음", 1: "한 번 안내"}.get(len(said), f"{len(said)}번 안내")]
  else:
    items["prompt"] = ["unknown", "내비 안내를 찾지 못함"]

  states = {s for s, _ in items.values()}
  if holes:
    verdict = "unknown"
  elif not q["scored"]:
    verdict = "driver"
  elif "fail" in states:
    verdict = "fail"
  elif items["signal"][0] == "driver" or items["hold"][0] == "driver":
    verdict = "driver"
  else:
    verdict = "unknown" if "unknown" in states else "pass"
  return verdict, items, numbers


def ghosts(x, r):
  """Turn signals the code gave by itself where the navigation asked for nothing on that side: [time, side]."""
  out, info = [], x.nav[:, N["info"]]
  for a, b in runs(r.model[:, 1] > 0):
    if r.model[a, 4] > 0:            # the driver's own blinker
      continue
    side = int(r.model[a, 1])
    near = info[(x.nav_t > x.model_t[a] - 3.) & (x.nav_t <= x.model_t[a] + .1)]
    if not np.isin(near, (1, 3, 7) if side == 1 else (2, 4, 6)).any():        # xTurnInfo: turns, forks and U-turns to that side
      out.append([round(float(x.model_t[a]), 2), "left" if side == 1 else "right"])
  return out


def differences(a, b):
  """What another code changes on one turn, in words; empty when nothing worth showing."""
  (va, ia, na), (vb, ib, nb) = a, b
  out = []
  one_sided = (na["lead"] is None) != (nb["lead"] is None)
  for k, name in ITEMS.items():
    if one_sided and k in ("hold", "end"):
      continue                                   # follows from the signal itself
    if ia[k][0] != ib[k][0] or (one_sided and k == "signal"):
      out.append(f"{name}: {ia[k][1]} → {ib[k][1]}")
  for k, name in (("lead", "신호 켜지는 때"), ("off", "신호 꺼지는 때")):
    if na[k] is not None and nb[k] is not None and abs(na[k] - nb[k]) > SHIFT_S and not (k == "lead" and ia["signal"][0] != ib["signal"][0]):
      change = na[k] - nb[k] if k == "lead" else nb[k] - na[k]
      out.append(f"{name}: {abs(change):.1f}초 {'늦어짐' if change > 0 else '빨라짐'}")
  if na["slow_m"] is not None and nb["slow_m"] is not None and abs(na["slow_m"] - nb["slow_m"]) > SHIFT_M:
    out.append(f"감속 시작: {na['slow_m']}m 전 → {nb['slow_m']}m 전")
  return out


# *** results on disk ***

def settings_id(settings):
  return "" if not settings else "-" + hashlib.sha1(json.dumps(settings, sort_keys=True).encode()).hexdigest()[:8]


def result_path(route, code, settings=None):
  return os.path.join(DIR, f"{route}--{code}{settings_id(settings)}.v{VERSION}.{INPUT_VERSION}.json")


def ready(route, segments):
  return any(os.path.exists(input_path(f"{route}--{n}")) for n in segments)


def judge(route, segments, rev, settings=None, inputs=None, code=None):
  """The whole answer for one drive and one code. rev: a commit, carcode.NOW, or "log" for the car's own answers."""
  d = Drive(route, segments)
  x = inputs or Inputs(route, segments)
  if not d.ok or not x.ok:
    return None
  car = logged(x)
  turns = find_turns(d)
  same_code = rev in ("log", x.git) and not settings
  out = {"route": route, "git": x.git[:9], "t0": float(d.t[0]), "match": None}
  if rev == "log":
    r = car
  else:
    code = code or carcode.load(rev)
    r = run(x, code, settings)
    out["match"] = agreement(x, r)
    grid = d.t[::5]                                         # as the graphs: every 0.1 s
    i = np.clip(np.searchsorted(x.model_t, grid, side="right") - 1, 0, None)
    j = np.clip(np.searchsorted(x.nav_t, grid, side="right") - 1, 0, None)
    out["latch"] = _packed(r.model[i, 1].astype(int).tolist())
    out["cap"] = _packed(np.round(r.nav[j, 0], 1).tolist())
    out["prompt"] = _packed(r.plan[np.clip(np.searchsorted(x.plan_t, grid, side="right") - 1, 0, None), 0].astype(int).tolist()) if len(x.plan_t) else []
  out["turns"] = [[round(q["t"], 2), *judge_turn(x, d, r, car, q, same_code)] for q in turns]
  out["ghosts"] = ghosts(x, r)
  return out


def compare(before, after, prefix=""):
  """What one code changes against another on every drive that has both answers: {turns: [...], ghosts: [before, after], ...}. before,
  after: code ids. A turn is better or worse by its verdict; "changed" only shifts within the same verdict."""
  good = {"fail": 0, "unknown": 1, "driver": 1, "pass": 2}
  out = {"turns": [], "count": [dict.fromkeys(VERDICTS, 0), dict.fromkeys(VERDICTS, 0)], "ghosts": [0, 0], "drives": 0, "missing": 0}
  for route, segments in sorted(available().items()):
    if not route.startswith(prefix) or not ready(route, segments):
      continue
    a, b = load(route, before), load(route, after)
    if not a or not b or "turns" not in a or "turns" not in b:
      out["missing"] += not (a and "empty" in a)
      continue
    out["drives"] += 1
    for i, x in enumerate((a, b)):
      out["ghosts"][i] += len(x["ghosts"])
    for p, q in zip(a["turns"], b["turns"], strict=True):
      out["count"][0][p[1]] += 1
      out["count"][1][q[1]] += 1
      words = differences(p[1:], q[1:])
      if words or p[1] != q[1]:
        step = good[q[1]] - good[p[1]]
        out["turns"].append({"route": route, "t": p[0], "t0": a["t0"], "side": p[3]["side"], "angle": p[3]["angle"], "before": p[1], "after": q[1],
                             "kind": "better" if step > 0 else "worse" if step < 0 else "changed", "words": words})
  return out


def run_all(rev, prefix="", progress=None, processes=PROCESSES):
  """Judges every drive with one code (a folder), unless it is there already."""
  name = carcode.code_id(rev)
  os.makedirs(DIR, exist_ok=True)
  jobs = [(r, s, [rev], None) for r, s in sorted(available().items(), key=lambda q: -len(q[1]))
          if r.startswith(prefix) and ready(r, s) and not os.path.exists(result_path(r, name))]
  errors = []
  if jobs:
    with Pool(min(processes, len(jobs)), initializer=ingest.low_priority) as pool:
      for i, (route, err) in enumerate(pool.imap_unordered(_job, jobs), 1):
        if err:
          errors.append(f"{route[:8]}: {err}")
        if progress:
          progress(i, len(jobs))
  return name, errors


def _packed(values):
  """[[value, how many times in a row], ...]"""
  out = []
  for v in values:
    if out and out[-1][0] == v:
      out[-1][1] += 1
    else:
      out.append([v, 1])
  return out


def _job(item):
  route, segments, revs, settings = item
  try:
    x = Inputs(route, segments)
    for rev in revs:
      if rev == "then":
        rev = x.git
      name = "log" if rev == "log" else carcode.code_id(rev)
      file = result_path(route, name, settings if rev != "log" else None)
      if os.path.exists(file):
        continue
      try:
        out = judge(route, segments, rev, settings, x)
      except carcode.CodeMissing:
        out = {"route": route, "git": x.git[:9], "missing": True}
      if out is None:
        out = {"route": route, "empty": True}
      tmp = f"{file}.{os.getpid()}.tmp"
      with open(tmp, "w", encoding="utf8") as f:
        json.dump(out, f, ensure_ascii=False, separators=(",", ":"))
      os.replace(tmp, file)
    return route, None
  except Exception as e:
    return route, repr(e)[:300]


def load(route, code, settings=None):
  try:
    with open(result_path(route, code, settings), encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def todo(prefix="", settings=None):
  """The drives whose verdicts are not there yet. New inputs of a drive are judged again (see atc_inputs)."""
  os.makedirs(DIR, exist_ok=True)
  now, out = carcode.code_id(carcode.NOW), []
  for route, segments in sorted(available().items(), key=lambda q: -len(q[1])):
    if not route.startswith(prefix) or not ready(route, segments):
      continue
    newest = max(os.path.getmtime(input_path(f"{route}--{n}")) for n in segments if os.path.exists(input_path(f"{route}--{n}")))
    for f in os.listdir(DIR):
      if f.startswith(route) and os.path.getmtime(os.path.join(DIR, f)) < newest:
        os.remove(os.path.join(DIR, f))
    if settings:
      revs = [carcode.NOW] if not os.path.exists(result_path(route, now, settings)) else []
    else:
      git = drive_commit(route, segments)
      revs = [r for r, name in (("log", "log"), ("then", git and carcode.code_id(git)), (carcode.NOW, now)) if name is None or not os.path.exists(result_path(route, name))]
    if revs:
      out.append((route, segments, revs, settings))
  return out


_commits = {}


def drive_commit(route, segments):
  if route not in _commits:
    for n in segments:
      file = input_path(f"{route}--{n}")
      if os.path.exists(file):
        with np.load(file) as z:
          if "empty" not in z:
            _commits[route] = json.loads(str(z["text"]))["meta"]["git"]
            break
  return _commits.get(route)


def summary(route, segments, settings=None, lanes=False):
  """What the window shows for a drive: every turn with its verdicts, and what the working folder changes on it.
  With settings, the working folder with those settings is compared with the working folder as it is."""
  git = drive_commit(route, segments)
  if not git:
    return None
  car, then, now = load(route, "log"), load(route, carcode.code_id(git)), load(route, carcode.code_id(carcode.NOW), settings)
  if car is None or then is None or "turns" not in car:
    return None
  if "turns" not in then:                      # this PC does not have the commit
    then = None
  now = now if now and "turns" in now else None
  base = (load(route, carcode.code_id(carcode.NOW)) if settings else then) or car
  rows, count = [], dict.fromkeys(VERDICTS, 0)
  for i, (t, *mine) in enumerate(car["turns"]):
    q = {"t": t, "side": mine[2]["side"], "angle": mine[2]["angle"], "changed": differences(base["turns"][i][1:], now["turns"][i][1:]) if now else []}
    for name, one in (("car", mine), ("then", then and then["turns"][i][1:]), ("now", now and now["turns"][i][1:])):
      q[name] = one and {"verdict": one[0], "items": one[1], "lead": one[2]["lead"]}
    q["same"] = then is not None and all(mine[1][k][0] == then["turns"][i][2][k][0] for k in ITEMS)
    count[mine[0]] += 1
    rows.append(q)
  match = then and then["match"]
  out = {"route": route, "git": git[:9], "t0": car["t0"], "match": match and {k: match.get(k) for k in MATCH},
         "low": match is None or any((match.get(k) or 100.) < v for k, v in MATCH.items()),
         "turns": rows, "count": count, "changed": sum(bool(q["changed"]) for q in rows), "now": now is not None,
         "ghosts": {k: (v or {}).get("ghosts") for k, v in (("car", car), ("then", then), ("now", now))}}
  if lanes and now:
    out["lanes"] = {k: now[k] for k in ("latch", "cap")}
  return out


def main():
  prefix = sys.argv[1] if len(sys.argv) > 1 else ""
  begin, jobs = time.monotonic(), todo(prefix)
  with Pool(PROCESSES, initializer=ingest.low_priority) as pool:
    for route, err in pool.imap_unordered(_job, jobs):
      if err:
        print(route, err)
  print(f"{len(jobs)} drives in {time.monotonic() - begin:.0f} s")
  count = {k: dict.fromkeys(VERDICTS, 0) for k in ("car", "then", "now")}
  for route, segments in sorted(available().items()):
    s = summary(route, segments) if route.startswith(prefix) and ready(route, segments) else None
    if s is None:
      continue
    m = s["match"] or {}
    print(f"\n{route[:8]} {s['git']}  latch {m.get('latch')}  cap {m.get('cap')}{'  LOW' if s['low'] else ''}  ghosts {[len(v or []) for v in s['ghosts'].values()]}")
    for q in s["turns"]:
      for k in count:
        if q[k]:
          count[k][q[k]["verdict"]] += 1
      bad = [f"{ITEMS[k]}: {v[1]}" for k, v in q["car"]["items"].items() if v[0] not in ("pass", "none")]
      print(f"  {q['t']:9.1f}  " + " / ".join(VERDICTS[q[k]["verdict"]] if q[k] else "-" for k in count) + "  " + "; ".join(bad) + ("   바뀜: " + "; ".join(q["changed"]) if q["changed"] else ""))
  print()
  for k, v in count.items():
    print(k, {VERDICTS[a]: b for a, b in v.items()})


if __name__ == "__main__":
  main()
