#!/usr/bin/env python3
"""The remembered lane changes before a turn (frogpilot/controls/lib/equinox_lane_memory.py) for the replay's window: what the comma 3
remembers, what the code of the working folder would have done with it on every drive, and the owner's corrections.

  python lane_monitor.py [start of a route name]      the ready places on every drive, and what went wrong there

The comma 3 has the memory (/data/log/equinox); fetch() copies it to this PC. Without a copy the visits lane_memory.py learned here are
shown. Every drive is run with the memory of the other drives only: with its own visit in it the answer would be known beforehand.

The car switches a ready place on by itself after enough right starts in a row; the owner can do it at once, or keep a place off for good.
A correction (that, or a visit taken out) is kept in edits.json until send() writes it to the comma 3, which reads the files when
it starts: it is restarted, and only while the car is off. The files hold places the driver goes to: never commit them.
"""
import base64
import hashlib
import json
import math
import os
import subprocess
import sys
import threading
import time
from multiprocessing import Pool

import numpy as np

import carcode
import device
import ingest
import lane_memory
import mapdata
from atc_inputs import path as input_path
from config import CACHE, local_rlogs
from drive import CLOCK_SET, Drive, available

VERSION = 3
DIR = lane_memory.DIR
COPY = os.path.join(DIR, "comma3.json")            # what fetch() brought
LEARNED = os.path.join(DIR, "lane_memory_visits2.jsonl")
EDITS = os.path.join(DIR, "edits.json")
RUNS = os.path.join(DIR, "runs")
FILES = (carcode.LIB + "equinox_lane_memory.py", carcode.LIB + "equinox_desire.py")
PROCESSES = 4
NEAR_M = 80.                  # a drive with no fix this close to a ready place has nothing to say about it
SAME_VISIT_S = 5              # the car's own clock against the one worked out from the log
DRIVE_MAX_S = 6 * 3600.
MODES = {0: "끄기", 1: "기록만", 2: "켜기"}
SIDE = {"left": "좌회전", "right": "우회전"}
LABELS = {"moved": "옮김", "stayed": "안 옮김", "already": "이미 그 차로", "late": "깜빡이 늦음", "unclear": "불확실"}
CONDITIONS = {"blinker": "깜빡이를 켜지 않음", "speed": "15km/h보다 느림", "dist": "회전까지 100~500m가 아님", "bsm": "옆에 차가 있음",
              "steer": "조향이 꺼져 있음", "hands": "핸들을 반대로 밂", "lane": "옆 차로가 보이지 않음"}
BY_CODE = ("lane",)           # the one condition that can be wrong; the others are the driver's or the road's doing
OFF = {"pushed back": "운전자가 되밀었음", "cut short": "차선변경이 중간에 끊겼음", "no line crossed": "차선을 넘지 못했음"}
HELD = "owner"                # equinox_lane_memory.OWNER
RULE = ("준비된 자리(옮김 3번 이상)를 지금 코드와 다른 주행의 기억으로 다시 돌렸을 때 기억이 운전자와 다르게 판단함: 옮기지 않았는데 시작, 너무 이르거나 늦게 시작, "
        "깜빡이를 켜고 옮겼는데 시작하지 않음")
RULE_BACK = "차가 기억으로 시작한 차선변경을 운전자가 되밀었거나, 중간에 끊겼거나, 차선을 넘지 못함. 차가 그 자리를 스스로 끔"


class MonitorError(Exception):
  """Shown to the owner as it is."""


def _read(path, empty):
  try:
    with open(path, encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return empty


def _write(path, data):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.{threading.get_ident()}.tmp"
  with open(tmp, "w", encoding="utf8") as f:
    json.dump(data, f, ensure_ascii=False)
  os.replace(tmp, path)


def code_id(rev=carcode.NOW):
  h = hashlib.sha1()
  for name in FILES:
    with open(os.path.join(carcode.folder(rev), name), "rb") as f:
      h.update(f.read().replace(b"\r\n", b"\n"))
  return h.hexdigest()[:12]


def key_of(line):
  """What a visit is called: its side and when it was made. None: the line is not whole."""
  try:
    q = json.loads(line)
    return f"{q['side']}@{int(q['when'])}"
  except (ValueError, KeyError, TypeError):
    return None


# *** the memory: the comma 3's, with the owner's corrections ***

def edits():
  """places: [{side, la, lo, h, on}], out: {visit: its line}, back: {visit: its line}, not in the comma 3 yet."""
  return {"places": [], "out": {}, "back": {}} | _read(EDITS, {})


def source():
  copy = _read(COPY, None)
  if copy:
    return {"from": "car", "time": copy["time"], "mode": copy["mode"], "visits": copy["visits"], "places": copy["places"], "log": copy["log"]}
  try:
    with open(LEARNED, encoding="utf8") as f:
      return {"from": "pc", "time": os.path.getmtime(LEARNED), "mode": None, "visits": f.read(), "places": "", "log": ""}
  except OSError:
    return None


def corrected(visits, change):
  """The text of the visits file with the corrections in it, in the order they were made."""
  lines = [q for q in visits.splitlines() if q.strip()]
  have = {key_of(q) for q in lines}
  lines = [q for q in lines if key_of(q) not in change["out"]] + [q for k, q in change["back"].items() if k not in have]
  if change["back"]:
    lines.sort(key=lambda q: int((key_of(q) or "@0").split("@")[1]))
  return "".join(q + "\n" for q in lines)


def waiting(src, change):
  have = {key_of(q) for q in src["visits"].splitlines()}
  return len(change["places"]) + sum(k in have for k in change["out"]) + sum(k not in have for k in change["back"])


# *** in a process of its own: the car's module ***

def _memory(lm, text):
  memory = lm.Memory(None)
  visits = []
  for line in text.splitlines():
    try:
      visits.append(lm.Visit.load(line))
    except (ValueError, KeyError, TypeError):
      continue
  memory.set(visits[-lm.VISITS_MAX:])
  return memory


def _approvals(lm, text):
  a = lm.Approvals(None)
  try:
    a.list = [r for r in json.loads(text or "[]") if r["side"] in lm.SIDES and all(math.isfinite(float(r[k])) for k in ("la", "lo", "h"))]
  except (ValueError, KeyError, TypeError):
    a.list = []
  return a


def _key(place):
  c = place.members[-1][1]
  return f"{place.side}@{c['la']:.6f}@{c['lo']:.6f}@{c['h']:.0f}"


def _settle(lm, memory, approvals, wanted):
  """Puts the owner's word on the places into the approvals, by the car's own rules. Returns what was refused."""
  refused = []
  for e in wanted:
    place = next((p for q in memory.places for p in q if p.side == e["side"] and p.is_at(e["la"], e["lo"], e["h"])), None)
    if not e["on"]:
      if place is not None:
        approvals.owner_off(place)               # stays off, whatever the car finds there, until the owner switches it on
    elif place is None or not place.ready:
      refused.append("준비되지 않은 자리는 켤 수 없습니다")
    elif not approvals.approve(place):
      refused.append("차가 끈 자리입니다. 직접 두 번 더 옮긴 뒤에 다시 켤 수 있습니다")
  return refused


def _right(approval):
  return int((approval or {}).get("right") or 0)


def _state(lm, p, approval, newest):
  """(id, what the window says)"""
  yes, no = p.counts[lm.MOVED], p.counts[lm.STAYED]
  if p.needless:
    return "needless", "차선변경이 필요 없는 자리"
  if -float(p.where["s"].min()) + lm.BEFORE_M < lm.TURN_DIST_MIN:
    return "close", "회전 100m 안이라 쓰지 못함"
  if yes < lm.MOVES_READY:
    return "learning", f"배우는 중: 옮김 {yes}/{lm.MOVES_READY}번"
  if not p.ready:
    return "doubtful", f"안 옮긴 때가 많음 ({no}번)"
  if approval is not None and approval.get("on"):
    return "on", "켜짐"
  row = f"연속 맞음 {_right(approval)}/{lm.RIGHT_NEEDED}"
  if approval is not None and approval.get("off") == HELD:
    return "held", "직접 끔. 자동으로 켜지지 않음"
  if approval is not None and approval.get("off"):
    left = approval.get("moves", 0) + 2 - yes
    return "off", f"차가 끔: {OFF.get(approval['off'], approval['off'])}. " + (f"{left}번 더 직접 옮기고 " if left > 0 else "") + f"{lm.RIGHT_NEEDED}번 연속 맞으면 다시 켜짐 ({row})"
  if newest - p.last_move >= lm.NOT_SEEN_FOR_S:
    return "old", "90일 넘게 옮기지 않아 쉬는 중"
  return "ready", f"자동 승인 대기: {row}"


def build(item):
  """Everything there is to say about the memory itself: the places, the visits, and the text the comma 3 would get."""
  visits, places, change = item
  _, lm = lane_memory.module()
  memory, approvals = _memory(lm, corrected(visits, change)), _approvals(lm, places)
  refused = _settle(lm, memory, approvals, change["places"])
  newest = max((v.when for v in memory.visits), default=0)
  out, where = [], []
  for turn, found in zip(memory.turns, memory.places, strict=True):
    for p in found:
      r, last = approvals.find(p), p.members[-1][1]
      state, text = _state(lm, p, r, newest)
      out.append({"key": _key(p), "side": p.side, "la": last["la"], "lo": last["lo"], "h": last["h"], "from": round(-float(p.where["s"].min())), "to": round(-float(p.where["s"].max())),
                  "counts": {k: p.counts[k] for k in LABELS}, "ready": p.ready, "state": state, "text": text, "starts": (r or {}).get("starts", 0), "done": (r or {}).get("done", 0),
                  "can": state in ("ready", "on", "held") or state == "off" and p.counts[lm.MOVED] >= r.get("moves", 0) + 2,
                  "edited": any(e["side"] == p.side and p.is_at(e["la"], e["lo"], e["h"]) for e in change["places"]),
                  "visits": [{"key": f"{v.side}@{v.when}", "label": label} for v, label in zip(turn, p.labels, strict=True) if label != lm.ELSEWHERE]})
      where.append((last["la"], last["lo"], math.radians(last["h"])))
  if where and os.path.exists(mapdata.FILE):
    la, lo, h = np.array(where).T
    for p, road, district in zip(out, mapdata.Ground(la, lo).roads(h), mapdata.Ground(la, lo).districts(), strict=True):
      p["road"], p["district"] = road, district
  keep = lambda v: {"key": f"{v.side}@{v.when}", "side": v.side, "when": v.when,
                    "changes": [{"m": round(-c["s"]), "la": c["la"], "lo": c["lo"], "by": c["by"], "real": c["real"]} for c in v.changes]}
  gone = [keep(lm.Visit.load(q)) for q in change["out"].values()]
  order = {"on": 0, "off": 1, "ready": 2, "held": 3, "old": 4, "doubtful": 5, "learning": 6, "close": 7, "needless": 8}
  out.sort(key=lambda p: (order[p["state"]], -p["counts"]["moved"], p["from"]))
  return {"places": out, "visits": [keep(v) for v in memory.visits], "out": gone, "refused": refused, "file": json.dumps(approvals.list), "need": lm.RIGHT_NEEDED}


def _reasons(met):
  """The conditions that were not met, the worst first. All of them met at some time, but never together: every one of them."""
  never = [k for k, share in met.items() if share == 0.]
  return never or sorted(met, key=met.get)


def replay(item):
  """One drive with the memory of the others: {rows: every pass of a ready place}. rev: carcode.NOW or a folder with changed code."""
  route, segments, rev, text = item
  _, lm = lane_memory.module(rev)
  full = _memory(lm, text)
  ready = [p for q in full.places for p in q if p.ready]
  d = Drive(route, segments)
  if not d.ok or not ready or not len(d.gps):
    return []
  la, lo = d.gps[:, 1], d.gps[:, 2]
  near = [p for p in ready if (np.hypot((la - p.where["la"][-1]) * lm.M_PER_DEG, (lo - p.where["lo"][-1]) * lm.M_PER_DEG * np.cos(np.radians(la))) < NEAR_M).any()]
  if not near:
    return []
  os.makedirs(os.path.dirname(lane_memory.gps_path("")), exist_ok=True)
  logs = local_rlogs()
  for seg in (f"{route}--{n}" for n in segments):
    if seg in logs and not os.path.exists(lane_memory.gps_path(seg)):
      lane_memory.read_gps((seg, logs[seg]))
  begin, end = (d.wall or 0) + float(d.t[0]) - SAME_VISIT_S, (d.wall or 0) + float(d.t[-1]) + SAME_VISIT_S
  own = [v for v in full.visits if begin <= v.when <= end]

  def known_as(p):
    c = p.members[-1][1]
    return next((q for q in ready if q.side == p.side and q.is_at(c["la"], c["lo"], c["h"])), None)

  # a place that is ready with this drive in it is used without it, too: it may only be one change short
  lm.Place.ready = property(lambda p: known_as(p) is not None)
  events = []
  lane = lm.LaneMemory(None, log=lambda line: events.append(json.loads(line)), mode=lm.LOG)
  lane.memory.set([v for v in full.visits if not any(v is q for q in own)])
  lane.memory.add = lambda visit: None
  at, look = {}, lane.memory.here

  def here(side, *where, **more):
    p = look(side, *where, **more)
    if p is not None:
      at[side] = p
    return p
  lane.memory.here = here

  rows, live = [], {}

  def row(side, place, t):
    return live.setdefault((side, _key(place)), {"side": side, "place": _key(place), "t": t, "first": t, "last": t, "notice": None, "start": None, "is": None, "why": None, "label": None})

  def close(side, t, when):
    visit = next((v for v in own if v.side == side and abs(v.when - when) <= SAME_VISIT_S), None) if when else None
    if visit is not None:
      own.remove(visit)                          # a wide corner counts as made more than once
      for p in ready:
        turn = next(q for q, found in zip(full.turns, full.places, strict=True) if p in found)
        label = next((x for v, x in zip(turn, p.labels, strict=True) if v is visit), lm.ELSEWHERE)
        if label != lm.ELSEWHERE:
          row(side, p, t).update(label=label, visit=f"{visit.side}@{visit.when}")
    for k in [k for k in live if k[0] == side]:
      q = live.pop(k)
      q["t"], q["turned"] = t, when is not None
      rows.append(q)

  for s in lane_memory.samples(route, segments):
    before, corner, pending = {side: list(q) for side, q in lane.starts.items()}, lane.last_corner, lane.pending
    lane.update(s)
    for e in events:
      side = e.get("side")
      if e["event"] in ("notice", "start", "pass"):
        place = lane.starts[side][-1][1] if e["event"] == "start" else lane.noticed[side][1] if e["event"] == "notice" and lane.noticed[side] else at.get(side)
        place = place and known_as(place)
        if place is None:
          continue
        q = row(side, place, e["t"])
        q["last"] = e["t"]
        if e["event"] == "notice":
          q["notice"] = q["notice"] or {"t": e["t"], "dist": e["dist"]}
        elif e["event"] == "start":
          q["start"] = q["start"] or {"t": e["t"], "dist": e["dist"], "kph": e["kph"]}
        elif q["start"] is None:
          q["why"] = _reasons(e["met"])
      elif e["event"] == "turn":
        for (_, p), got in zip(before[side], e["starts"], strict=False):
          p = known_as(p)
          q = live.get((side, _key(p))) if p else None
          if q is not None and q["is"] is None:
            q["is"], q["at"] = got["is"], got["at"]
      elif e["event"] == "no_turn":
        close(side, e["t"], None)
    events.clear()
    if lane.last_corner != corner:              # the turn was made, whether or not anything was written about it
      close(pending[0] if pending else lm.LEFT if s.info == 1 else lm.RIGHT, s.t, s.when)
  for side in lm.SIDES:
    close(side, lane.t or 0., None)
  return [q for q in rows if q["notice"] or q["start"] or q["why"] or q["label"]]


def verdict(q):
  """(right, wrong, driver or none, what the window says) for one row of replay()."""
  m = lambda x: f"회전 {x}m 앞"
  if q["start"]:
    if q["is"] is None:
      return "none", f"{m(q['start']['dist'])}에서 시작. 회전하지 않아 맞는지 알 수 없음"
    at = m(q.get("at", q["start"]["dist"]))
    return {"right": ("right", f"{at}에서 시작, 운전자와 같음"), "wrong": ("wrong", f"{at}에서 시작하는데 운전자는 옮기지 않았음"),
            "early": ("wrong", f"{at}에서 시작. 운전자보다 너무 이름"), "late": ("wrong", f"{at}에서 시작. 운전자가 옮긴 뒤임")}[q["is"]]
  why = ", ".join(CONDITIONS.get(k, k) for k in q["why"] or [])
  if q["label"] != "moved":
    return "none", ("안내만 하고 시작하지 않음" if q["notice"] else "시작하지 않음") + (f": {why}" if why else "")
  if q["why"] and not any(k in BY_CODE for k in q["why"]):
    return "driver", f"옮겼지만 시작 조건이 아니었음: {why}"
  return "wrong", "운전자는 옮겼는데 시작하지 않음: " + (why or "자리를 알아보지 못함")


def problem(q):
  """A row of replay() as a moment of the problem list, or None. Its time is the turn's: that does not move when the code changes."""
  kind, text = verdict(q)
  if kind != "wrong":
    return None
  a, b = (q["start"]["t"] - 5., q["start"]["t"] + 6.) if q["start"] else (q["first"] - 5., q["last"] + 3.) if q["last"] < q["t"] else (q["t"] - 25., q["t"])
  return {"t": q["t"], "from": a, "to": b, "text": f"{SIDE[q['side']]}: {text}", "level": 2 if q["is"] == "wrong" else 1, "side": q["side"], "place": q["place"]}


def _run_path(route):
  return os.path.join(RUNS, route + ".json")


def _stamp(route, segments, code, text):
  return [VERSION, code, hashlib.sha1(text.encode()).hexdigest()[:12], len(segments), max((os.path.getmtime(f) for n in segments if os.path.exists(f := input_path(f"{route}--{n}"))), default=0)]


def job(item):
  route, segments, rev, text, stamp = item
  try:
    rows = replay((route, segments, rev, text))
    if stamp is not None:
      _write(_run_path(route), {"stamp": stamp, "rows": rows})
    return route, rows, None
  except Exception as e:
    return route, None, repr(e)[:300]


def check(moments, tree):
  """{key: "fixed", "still" or "unknown"}: what the code in this folder does at these moments of the kind "memory"."""
  text, avail, out = Monitor().text(), available(), {}
  routes = [r for r in dict.fromkeys(m["route"] for m in moments) if r in avail]
  if text and routes:
    with Pool(min(PROCESSES, len(routes)), initializer=ingest.low_priority) as pool:
      for route, rows, _ in pool.imap_unordered(job, [(r, avail[r], tree, text, None) for r in routes]):
        for m in (m for m in moments if m["route"] == route and rows is not None):
          out[m["key"]] = "still" if any(abs(q["t"] - m["t"]) < 3. and q["side"] == m.get("side") and problem(q) for q in rows) else "fixed"
  return {m["key"]: out.get(m["key"], "unknown") for m in moments}


def compare(before, after, prefix=""):
  """Every pass of a ready place whose answer the code changes: (rows looked at, [(route, t, text before, text after)]). For fixtool.py."""
  text = Monitor().text()
  drives = [(r, s) for r, s in available().items() if r.startswith(prefix) and any(os.path.exists(input_path(f"{r}--{n}")) for n in s)] if text else []
  with Pool(PROCESSES, initializer=ingest.low_priority) as pool:
    a, b = ({r: (rows, err) for r, rows, err in pool.imap_unordered(job, [(r, s, rev, text, None) for r, s in drives])} for rev in (before, after))
  errors = [f"{r[:8]}: {e}" for q in (a, b) for r, (_, e) in q.items() if e]
  words = lambda rows: {(q["side"], q["place"], round(q["t"])): (q["t"], f"{SIDE[q['side']]}: {verdict(q)[1]}") for q in rows or []}
  count, out = 0, []
  for r, _ in sorted(drives):
    x, y = words(a[r][0]), words(b[r][0])
    count += len(x)
    out += [(r, (x.get(k) or y[k])[0], (x.get(k) or (0, "-"))[1], (y.get(k) or (0, "-"))[1]) for k in sorted(x | y, key=str) if (x.get(k) or (0, ""))[1] != (y.get(k) or (0, ""))[1]]
  return count, out, errors


# *** the car's own word: lane_memory.jsonl ***

def told(log):
  """What the car wrote about its starts and places, by this version of the code."""
  out = []
  for line in log.splitlines():
    try:
      e = json.loads(line)
      if e["event"] in ("start", "off", "not_started", "ready", "approved") or e["event"] == "turn" and "starts" in e:
        out.append({"when": float(e["when"]), **{k: e.get(k) for k in ("event", "side", "sent", "dist", "why", "starts")}})
    except (ValueError, KeyError, TypeError):
      continue
  return out


# *** the comma 3 ***

READ = r"""
import hashlib, json, os, sys
D, P = os.getenv("EQ_LOG", "/data/log/equinox"), os.getenv("EQ_PARAMS", "/data/params/d")
def text(path):
  try:
    with open(path, encoding="utf8", errors="replace", newline="") as f: return f.read()
  except OSError: return ""
if text(P + "/IsOnroad").strip() == "1": print(json.dumps({"driving": True})); sys.exit()
names = {"visits": "lane_memory_visits2.jsonl", "places": "lane_memory_places.json", "log": "lane_memory.jsonl", "log1": "lane_memory.jsonl.1"}
stamp = [[os.path.getmtime(D + "/" + n), os.path.getsize(D + "/" + n)] if os.path.exists(D + "/" + n) else None for n in names.values()] + [text(P + "/EquinoxLaneMemory").strip()]
if stamp == json.loads(KNOWN): print(json.dumps({"same": True})); sys.exit()
out = {k: text(D + "/" + n) for k, n in names.items()}
out.update(stamp=stamp, mode=stamp[-1])
print(json.dumps(out))
"""
# The files must still be what the corrections were made from, and the car must be off right before each step.
WRITE = r"""
import base64, hashlib, json, os, shutil, subprocess, sys
D, P = os.getenv("EQ_LOG", "/data/log/equinox"), os.getenv("EQ_PARAMS", "/data/params/d")
new = json.loads(base64.b64decode(DATA))
def text(path):
  try:
    with open(path, encoding="utf8", errors="replace", newline="") as f: return f.read()
  except OSError: return ""
def off(): return text(P + "/IsOnroad").strip() == "0" and text(P + "/IsOffroad").strip() == "1"
def end(word): print(word); sys.exit()
if not off(): end("driving")
for name, (was, now) in new.items():
  if hashlib.sha1(text(D + "/" + name).encode()).hexdigest() != was: end("changed")
for name, (was, now) in new.items():
  path = D + "/" + name
  with open(path + ".tmp", "w", encoding="utf8", newline="") as f:
    f.write(now); f.flush(); os.fsync(f.fileno())
for name in new:
  path = D + "/" + name
  if os.path.exists(path): shutil.copy2(path, path + ".before")
  os.replace(path + ".tmp", path)
os.sync() if hasattr(os, "sync") else None
if not off(): end("later")
print("restart", flush=True)
subprocess.run(os.getenv("EQ_REBOOT", "sudo reboot"), shell=True)
"""


def _python(command, script, timeout=60):
  """The last line the script prints on the comma 3. command: the ssh to it."""
  try:
    r = subprocess.run([*command, "python3 -"], input=script.encode(), capture_output=True, timeout=timeout, check=False, creationflags=device.NO_WINDOW)
  except (OSError, subprocess.TimeoutExpired):
    raise MonitorError("콤마3와 연결이 끊겼습니다. 다시 눌러 주세요.") from None
  lines = r.stdout.decode("utf8", "replace").strip().splitlines()
  if not lines:
    raise MonitorError("콤마3에서 답을 받지 못했습니다: " + r.stderr.decode("utf8", "replace").strip()[-200:])
  return lines[-1]


def fetch(host, again=False):
  """Copies the memory from the comma 3. True when it is another one than before. Reads only, and nothing while the car is driven."""
  known = json.dumps((_read(COPY, {}) if not again else {}).get("stamp"))
  got = json.loads(_python(device.ssh(host), f"KNOWN = {known!r}\n" + READ))
  if got.get("driving"):
    raise MonitorError("주행 중입니다. 시동을 끈 뒤에 읽을 수 있습니다.")
  if got.get("same"):
    return False
  mode = int(got["mode"]) if got["mode"].isdigit() and int(got["mode"]) in MODES else 1            # as equinox_lane_memory.read_mode
  _write(COPY, {"time": time.time(), "stamp": got["stamp"], "mode": mode, "visits": got["visits"], "places": got["places"], "log": got["log1"] + got["log"]})
  return True


SENT = {"driving": "주행 중입니다. 시동을 끈 뒤에 보내 주세요.", "changed": "보내는 사이에 콤마3의 기록이 바뀌었습니다. 다시 눌러 주세요."}


class Monitor:
  """What the window asks for. changed: called when the memory or the corrections are not what they were."""
  def __init__(self, changed=lambda: None):
    self.changed = changed
    self.state = {"busy": None, "error": None, "note": None}
    self.lock = threading.RLock()              # the files
    self.sending = threading.Lock()
    self.built = None, None
    self.rows, self.left = {}, 0               # replay() of every drive, and how many drives are still to be run again

  # *** the memory ***

  def view(self):
    """build() for the memory and corrections of now, or None without a memory."""
    with self.lock:
      src, change = source(), edits()
      if src is None:
        return None
      stamp = [code_id(), src["visits"], src["places"], change]
      if self.built[0] != stamp:
        with Pool(1, initializer=ingest.low_priority) as pool:
          self.built = stamp, pool.apply(build, ((src["visits"], src["places"], change),))
      return self.built[1] | {"from": src["from"], "time": src["time"], "mode": src["mode"], "log": src["log"], "pending": waiting(src, change)}

  def text(self):
    src = source()
    return corrected(src["visits"], edits()) if src else ""

  def todo(self):
    text, code = self.text(), code_id()
    if not text:
      self.rows, self.left = {}, 0
      return []
    os.makedirs(RUNS, exist_ok=True)
    out, rows = [], {}
    for route, segments in sorted(available().items(), key=lambda q: -len(q[1])):
      if not any(os.path.exists(input_path(f"{route}--{n}")) for n in segments):
        continue                               # no navigation: the memory had nothing to do
      stamp, kept = _stamp(route, segments, code, text), _read(_run_path(route), {})
      if kept.get("stamp") == stamp:
        rows[route] = kept["rows"]
      else:
        out.append((route, segments, carcode.NOW, text, stamp))
    self.rows, self.left = rows, len(out)
    return out

  def window(self, results):
    """For /api/memory. results: score.score_all(), to tell the drive of each visit."""
    v = self.view()
    if v is None:
      return None
    drives = sorted((r["start"], r["route"]) for r in results if r["start"])

    def drive_of(when):
      begin = max((q for q in drives if q[0] <= when + SAME_VISIT_S), default=None)
      return {"route": begin[1], "at": round(when - begin[0], 1)} if begin and when - begin[0] < DRIVE_MAX_S else {"route": None, "at": None}
    t0 = {r["route"]: r.get("t0") or 0. for r in results}
    rows = [{**q, "route": route, "at": round(q["t"] - t0.get(route, 0.), 1), "verdict": verdict(q)} for route, found in self.rows.items() for q in found]
    out = {k: v[k] for k in ("from", "time", "mode", "places", "refused", "pending", "need")}
    return out | {"visits": [q | drive_of(q["when"]) for q in v["visits"]], "out": [q | drive_of(q["when"]) for q in v["out"]], "rows": rows,
                  "car": [e | drive_of(e["when"]) for e in told(v["log"])], "left": self.left, "state": self.state, "labels": LABELS, "modes": MODES, "moves": 3}

  def problems(self, results):
    """{route: [moments]} for problems.collect(): "memory" the code of now would do wrong, "back" went wrong in the car."""
    out = {}
    for route, found in list(self.rows.items()):
      turns = {}
      for m in (m for q in found if (m := problem(q))):           # two places before one turn are one moment
        was = turns.get((m["t"], m["side"]))
        turns[m["t"], m["side"]] = m | {"kind": "memory"} if was is None else was | {"from": min(was["from"], m["from"]), "to": max(was["to"], m["to"]), "level": max(was["level"], m["level"]),
                                                                                    "text": was["text"] + " / " + m["text"].split(": ", 1)[1]}
      out[route] = list(turns.values())
    drives = sorted((r["start"], r["route"], r.get("t0") or 0.) for r in results if r["start"])
    src = source()
    for e in told(src["log"]) if src else []:
      begin = max((q for q in drives if q[0] <= e["when"] + SAME_VISIT_S), default=None)
      if e["event"] == "off" and begin and e["when"] - begin[0] < DRIVE_MAX_S:
        t = begin[2] + e["when"] - begin[0]
        out.setdefault(begin[1], []).append({"t": t, "from": t - 8., "to": t + 4., "level": 2, "side": e["side"], "kind": "back",
                                             "text": f"{SIDE.get(e['side'], '')}: 기억으로 시작한 차선변경, {OFF.get(e['why'], e['why'])}. 차가 이 자리를 껐음"})
    return out

  # *** corrections ***

  def edit_place(self, key, on):
    with self.lock:
      place = next((p for p in (self.view() or {"places": []})["places"] if p["key"] == key), None)
      if place is None or on and not place["can"]:
        raise MonitorError("지금은 켤 수 없는 자리입니다.")
      if not on and place["state"] not in ("on", "off", "ready"):
        raise MonitorError("준비된 자리만 끌 수 있습니다.")
      change, same = edits(), lambda e: e["side"] == place["side"] and abs(e["la"] - place["la"]) + abs(e["lo"] - place["lo"]) < 1e-3 and place["edited"]
      was = [e for e in change["places"] if same(e)]
      change["places"] = [e for e in change["places"] if not same(e)]
      if not was or was[-1]["on"] == on:       # the other way round it is only taken back
        change["places"].append({k: place[k] for k in ("side", "la", "lo", "h")} | {"on": on})
      _write(EDITS, change)
    self.changed()

  def edit_visit(self, key, keep):
    with self.lock:
      src, change = source(), edits()
      if src is None:
        raise MonitorError("차선 기억이 없습니다.")
      lines = {key_of(q): q for q in src["visits"].splitlines()}
      if keep:
        line = change["out"].pop(key, None)
        if line is None:
          raise MonitorError("뺀 기록이 아닙니다.")
        if key not in lines:
          change["back"][key] = line
      else:
        line = change["back"].pop(key, None) or lines.get(key)
        if line is None:
          raise MonitorError("이 기록을 찾지 못했습니다.")
        change["out"][key] = line
      _write(EDITS, change)
    self.changed()

  # *** the comma 3 ***

  def _host(self):
    try:
      found = device.find()
    except device.DeviceError as e:
      raise MonitorError(str(e)) from e
    if not found:
      raise MonitorError("콤마3를 찾지 못했습니다. 켜져 있고 이 PC와 같은 네트워크에 있는지 확인해 주세요.")
    if found["driving"]:
      raise MonitorError("주행 중입니다. 시동을 끈 뒤에 다시 눌러 주세요.")
    return found["host"]

  def start(self, what):
    """read: copies the memory again. send: puts the corrections into the comma 3 and restarts it."""
    if not self.sending.acquire(blocking=False):
      raise MonitorError("이미 콤마3와 주고받는 중입니다.")
    self.state = {"busy": what, "error": None, "note": None}
    threading.Thread(target=self._work, args=(what,), daemon=True).start()

  def _work(self, what):
    note = error = None
    try:
      note = self.send(self._host()) if what == "send" else "콤마3의 기록을 새로 읽었습니다." if fetch(self._host(), again=True) else None
    except (MonitorError, device.DeviceError) as e:
      error = str(e)
    except Exception as e:
      error = repr(e)[:300]
    finally:
      self.state = {"busy": None, "error": error, "note": note}
      self.sending.release()
      self.changed()

  def quietly(self, host):
    """After a look for new drives: takes the memory along when it is another one."""
    if not self.sending.acquire(blocking=False):
      return
    try:
      if fetch(host):
        self.changed()
    except (MonitorError, device.DeviceError, ValueError, KeyError):
      pass
    finally:
      self.sending.release()

  def send(self, host):
    with self.lock:
      fetch(host, again=True)
      src, change = source(), edits()
      if not waiting(src, change):
        raise MonitorError("보낼 것이 없습니다.")
      v = self.view()
      if v["refused"]:
        raise MonitorError(v["refused"][0])
      visits = corrected(src["visits"], change)
      sha = lambda text: hashlib.sha1(text.encode()).hexdigest()
      files = {"lane_memory_visits2.jsonl": (sha(src["visits"]), visits)} if visits != src["visits"] else {}
      if change["places"]:
        files["lane_memory_places.json"] = sha(src["places"]), v["file"]
      data = base64.b64encode(json.dumps(files).encode()).decode()
      word = _python(device.ssh(host), f"DATA = {data!r}\n" + WRITE)
      if word not in ("restart", "later"):
        raise MonitorError(SENT.get(word, "콤마3에 쓰지 못했습니다: " + word[:200]))
      # what was taken out stays known here: it can still be put back
      _write(EDITS, {"places": [], "out": change["out"], "back": {}})
      _write(COPY, _read(COPY, {}) | {"stamp": None, "time": time.time(), "visits": visits, "places": files.get("lane_memory_places.json", ("", src["places"]))[1]})
      return "콤마3에 넣고 다시 켰습니다. 1~2분 뒤부터 적용됩니다." if word == "restart" else "콤마3에 넣었습니다. 시동이 켜져 다시 켜지 못했으니, 주행이 끝난 뒤 콤마3를 다시 켜야 적용됩니다."


def main():
  prefix = sys.argv[1] if len(sys.argv) > 1 else ""
  begin, monitor = time.monotonic(), Monitor()
  jobs = [j for j in monitor.todo() if j[0].startswith(prefix)]
  with Pool(PROCESSES, initializer=ingest.low_priority) as pool:
    for route, _, err in pool.imap_unordered(job, jobs):
      if err:
        print(route, err)
  monitor.todo()
  v = monitor.view()
  if v is None:
    sys.exit("no lane memory on this PC: read it from the comma 3 in the window, or run lane_memory.py")
  print(f"{len(jobs)} drives in {time.monotonic() - begin:.0f} s; memory from the {v['from']}, {len(v['visits'])} visits, setting {v['mode']}")
  for p in v["places"]:
    if p["state"] not in ("learning", "close"):
      print(f"  {p['key'][:5]} {p['from']}~{p['to']} m {p.get('road', '')}  {p['text']}  {p['counts']}")
  for route, rows in sorted(monitor.rows.items()):
    for q in rows if route.startswith(prefix) else []:
      print(f"{route[:8]} {q['t']:9.1f} {SIDE[q['side']]} {LABELS.get(q['label'], '-')}: {' | '.join(verdict(q))}")


if __name__ == "__main__":
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  main()
