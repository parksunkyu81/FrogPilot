#!/usr/bin/env python3
"""Where the car begins its navigation turns (frogpilot/controls/lib/equinox_turn_memory.py), on this PC.

  python turn_memory.py              learn from every drive here -> <cache>/turn_memory/turn_memory_corners.jsonl, and list the corners
  python turn_memory.py --test       drive every drive again with the car's turn code: as it is, and with the memory of the drives before it
                                     (as it would have been in the car) or of all the other drives

app.py shows the corners on the map and in the ATC table, and at every turn of a known corner when the signal came and when it would have
come (window()). fetch() copies what the comma 3 remembers and wrote down; nothing is ever written there.

turn_memory_corners.jsonl belongs in /data/log/equinox/ on the comma 3 (read when it starts). It holds places the driver goes to: never commit it.
"""
import collections
import hashlib
import importlib
import json
import math
import os
import subprocess
import sys
import time
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import atc_replay
import carcode
import device
import ingest
import mapdata
from atc_inputs import CAR, MODEL, NAV, Inputs
from config import CACHE, local_rlogs
from drive import Drive, available
from score import find_turns

DIR = os.path.join(CACHE, "turn_memory")
WINDOW_DIR = os.path.join(DIR, "window")
COPY = os.path.join(DIR, "comma3.json")          # what fetch() brought
AGAIN = 2                  # what job("again") keeps: another number when it changes
CODE = [carcode.LIB + "equinox_turn_memory.py", *carcode.FILES]
GPS_DIR = os.path.join(CACHE, "lane_memory", "gps_v2")
DELAY_FRAMES = 3           # the thread, equinoxNavi at 10 Hz, modeld
EARLIER_S = 5.
LATE_M = 10.               # a signal that comes later than this before the car turns
PROCESSES = 8
SAME_TURN_S = 3            # the car's clock against the one worked out from its log
DRIVE_MAX_S = 6 * 3600.
C, N, M = ({k: i for i, k in enumerate(x)} for x in (CAR, NAV, MODEL))


# *** GPS with its accuracy, which the other caches leave out ***

def gps_path(seg):
  return os.path.join(GPS_DIR, seg + ".npy")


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
  os.makedirs(GPS_DIR, exist_ok=True)
  np.save(gps_path(seg), np.array(out, float).reshape(-1, 7))
  return seg


def samples(route, segments, x=None):
  """One sample per model frame, as equinox_turn_memory.read_sample gives it on the car. x: the drive's Inputs, if they are there already."""
  x, d = x or Inputs(route, segments), Drive(route, segments)
  if not x.ok or not d.ok or not len(x.nav_t):
    return
  files = [gps_path(f"{route}--{n}") for n in segments]
  gps = np.vstack([np.load(f) for f in files if os.path.exists(f)] or [np.zeros((0, 7))])
  gps = gps[np.argsort(gps[:, 0])]
  last = lambda t: np.searchsorted(t, x.model_t, side="right") - 1
  car, nav, fix, cur = np.maximum(last(x.car_t), 0), last(x.nav_t), last(gps[:, 0]), np.maximum(last(d.t), 0)
  curvature, blinker, steers = d["c"], np.where(d["lb"] > .5, 1, np.where(d["rb"] > .5, 2, 0)), d["lat"] > .5
  for i, t in enumerate(x.model_t):
    c = x.car[car[i]]
    n = x.nav[nav[i]] if nav[i] >= 0 and t - x.nav_t[nav[i]] < .5 else None
    f = gps[fix[i]] if fix[i] >= 0 else None
    yield SimpleNamespace(
      t=float(t), when=int((d.wall or 0) + t), v=float(c[C["v"]]), curvature=float(curvature[cur[i]]), pressed=bool(c[C["pressed"]]), torque=float(c[C["torque"]]),
      blinker=int(blinker[cur[i]]), steers=bool(steers[cur[i]]),
      latched=int(np.nan_to_num(x.model[i, M["latch"]])), info=int(n[N["info"]]) if n is not None else 0, dist=float(n[N["dist"]]) if n is not None else 0.,
      gps=None if f is None else SimpleNamespace(t=float(f[0]), la=float(f[1]), lo=float(f[2]), error=float(f[3]), ok=bool(f[4]), speed=float(f[5]), bearing=float(f[6])))


def module(rev=carcode.NOW):
  code = carcode.load(rev)
  return code, importlib.import_module("openpilot.frogpilot.controls.lib.equinox_turn_memory")


class Learned(list):
  """What a TurnMemory learned, line by line."""

  def of(self, turns):
    add = turns.memory.add
    turns.memory.add = lambda q: (self.append(json.dumps(q, separators=(",", ":"))), add(q))
    return self


def learn(item):
  """What one drive teaches: (route, its lines, what was written, frames, mean and longest time of a frame [s])."""
  ingest.low_priority()
  _, tm = module()
  events, took = [], []
  turns = tm.TurnMemory(None, log=lambda line: events.append(json.loads(line)))
  lines = Learned().of(turns)
  for s in samples(*item):
    start = time.perf_counter()
    turns.update(s)
    took.append(time.perf_counter() - start)
  return item[0], list(lines), events, len(took), sum(took) / max(len(took), 1), max(took, default=0.)


def signal_leads(x, d, m):
  """For every navigation turn: how far before the car began to turn the signal came on [m], None if it did not."""
  out, way = [], np.interp(x.model_t, d.t, d.dist)
  latch = m.model[:, 1]
  for q in find_turns(d):
    begin = float(np.interp(q["t"], d.t, d.dist))
    rel, side = way - begin, 1 if q["side"] == "left" else 2
    k = np.flatnonzero((x.model_t > q["t"] - 30.) & (x.model_t < q["end"]) & (rel < 15.) & (latch == side))
    lead = None
    if len(k):
      j = k[-1]
      while j > 0 and latch[j - 1] == side:
        j -= 1
      lead = -float(rel[j])
    before = (rel > -60.) & (rel < 0.) & (x.model_t > q["t"] - 30.)
    out.append({"t": q["t"], "side": q["side"], "end": q["end"], "scored": q["scored"], "lead": lead, "on_m": float(np.sum(np.diff(rel, append=rel[-1])[before & (latch == side)]))})
  return out


def packed(values):
  """[[value, how many times in a row]], as judge.py gives the window its lanes."""
  edge = np.r_[0, np.flatnonzero(np.diff(values)) + 1, len(values)]
  return [[int(values[a]), int(b - a)] for a, b in zip(edge[:-1], edge[1:], strict=True)]


def drive_again(item):
  """One drive through the car's turn code. cases: {name: lines of the corners it knows}."""
  ingest.low_priority()
  route, segments, cases = item
  code, tm = module()
  x, d = Inputs(route, segments), Drive(route, segments)
  if not x.ok or not d.ok or not len(x.nav_t):
    return {"route": route}
  s, now = list(samples(route, segments, x)), atc_replay.run(x, code)
  out = {"route": route, "now": {"turns": signal_leads(x, d, now), "frames": len(s)}}
  for name, lines in cases.items():
    events = []
    turns = tm.TurnMemory(None, log=lambda line, events=events: events.append(json.loads(line)), mode=tm.ON)
    turns.memory.set(lines)
    late = collections.deque([(0, 0.)] * DELAY_FRAMES)

    def memory(i, latched, turns=turns, late=late):
      s[i].latched = latched
      turns.update(s[i])
      late.append((turns.out, turns.left))
      return late.popleft()
    m = atc_replay.run(x, code, memory=memory)
    # a signal the memory brought where there was none to come: on in the new, off in the old and for the next EARLIER_S too, and no turn follows
    extra = (m.model[:, 1] > 0) & (now.model[:, 1] == 0)
    on = np.append(np.cumsum(now.model[:, 1] > 0), 0)
    near = on[np.minimum(np.arange(len(s)) + int(EARLIER_S / .05), len(s) - 1)] > on[:-1]
    for q in find_turns(d):
      near |= (x.model_t > q["t"] - 30.) & (x.model_t < q["end"] + 1.)
    lc = lambda a: (a.model[:, 3] >= 2)
    out[name] = {"turns": signal_leads(x, d, m), "events": events, "stray": int((extra & ~near).sum()), "lost": int(((now.model[:, 1] > 0) & (m.model[:, 1] == 0)).sum()),
                 "other_side": int(((now.model[:, 1] > 0) & (m.model[:, 1] > 0) & (now.model[:, 1] != m.model[:, 1])).sum()), "lane_change_frames": int((lc(m) != lc(now)).sum()),
                 "latch": packed(m.model[np.clip(np.searchsorted(x.model_t, d.t[::5], side="right") - 1, 0, None), 1]),           # every 0.1 s, as the graphs
                 "prompt_frames": int((m.plan[:, 0] != now.plan[:, 0]).sum())}
  return out


def pool(fn, items, size=PROCESSES):
  """In parallel, the longest drives first."""
  with Pool(size) as p:
    return sorted(p.imap_unordered(fn, sorted(items, key=lambda q: -len(q[1])), chunksize=1), key=lambda r: r["route"] if isinstance(r, dict) else r[0])


def learn_all():
  avail, logs = available(), local_rlogs()
  want = [(f"{r}--{n}", logs[f"{r}--{n}"]) for r, segments in avail.items() for n in segments if not os.path.exists(gps_path(f"{r}--{n}")) and f"{r}--{n}" in logs]
  if want:
    pool(read_gps, want, 5)
  return avail, pool(learn, list(avail.items()))


def when_of(lines):
  return min((json.loads(q)["when"] for q in lines), default=0)


def numbers(leads):
  return "10/50/90%% %s m, 늦음(%d m보다 가까움) %d" % ("/".join(f"{v:.0f}" for v in np.percentile(leads, (10, 50, 90))) if len(leads) else "-", LATE_M, sum(v < LATE_M for v in leads))


def test():
  avail, learned = learn_all()
  by = {r[0]: r[1] for r in learned}
  events = [e for r in learned for e in r[2] if e["event"] == "turn"]
  print(f"배우기: 회전 {len(events)}번 중 {sum(e['learned'] for e in events)}번 저장, 한 프레임 평균 {np.mean([r[4] for r in learned if r[3]]) * 1e3:.2f} ms, 최대 {max(r[5] for r in learned) * 1e3:.1f} ms")
  order = sorted((r for r in by if by[r]), key=lambda r: when_of(by[r]))
  items = []
  for r, segments in avail.items():
    t = when_of(by.get(r, [])) or None
    before = [q for o in order if o != r and t and when_of(by[o]) < t for q in by[o]]
    others = [q for o in order if o != r for q in by[o]]
    items.append((r, segments, {"그 전 주행만 앎": before, "다른 주행을 모두 앎": others}))
  results = [r for r in pool(drive_again, items) if "now" in r]
  with open(os.path.join(DIR, "test.json"), "w", encoding="utf8") as f:
    json.dump(results, f)
  for name in items[0][2]:
    pairs = [(a, b, r["route"]) for r in results for a, b in zip(r["now"]["turns"], r[name]["turns"], strict=True) if a["scored"]]
    e = [q for r in results for q in r[name]["events"]]
    turns = [q for q in e if q["event"] == "turn"]
    known = [q for q in turns if q["turns"]]
    lead = lambda k: [p[k]["lead"] if p[k]["lead"] is not None else -15. for p in pairs]
    print(f"\n{name}: 깜빡이를 켠 회전 {len(pairs)}번")
    print("  지금 코드  ", numbers(lead(0)))
    print("  기억을 켜면", numbers(lead(1)))
    a, b = np.array(lead(0)), np.array(lead(1))
    print(f"  앞당겨진 회전 {(b > a + 2).sum()}번, 늦어진 회전 {(b < a - 2).sum()}번, 제때로 바뀐 회전 {((a < LATE_M) & (b >= LATE_M)).sum()}번, 40m보다 이른 회전 {(a > 40).sum()} -> {(b > 40).sum()}번")
    off = np.array([q["off"] for q in known])
    print(f"  아는 모퉁이의 회전 {len(known)}번, 예측 오차 50/80/90% {np.round(np.percentile(np.abs(off), (50, 80, 90)), 1) if len(off) else '-'} m, 기억이 신호를 켬 {sum(q['used'] for q in known)}번")
    print(f"  지운 모퉁이 {collections.Counter(q['why'] for q in e if q['event'] == 'forgot')}")
    print("  회전이 아닌 곳에서 신호 %d, 사라진 신호 %d, 반대쪽 신호 %d, 차선변경이 달라진 %d, 안내가 달라진 %d 프레임 (전체 %d)" % (
      *(sum(r[name][k] for r in results) for k in ("stray", "lost", "other_side", "lane_change_frames", "prompt_frames")), sum(r["now"]["frames"] for r in results)))
  return results


# *** for the window (app.py): kept on disk, by the code and by what the memory knew ***

def code_id():
  h = hashlib.sha1()
  for name in CODE:
    with open(os.path.join(carcode.REPO, name), "rb") as f:
      h.update(f.read().replace(b"\r\n", b"\n"))
  return h.hexdigest()[:12]


def stored(route, kind, key):
  return os.path.join(WINDOW_DIR, f"{route}.{kind}.{key}.json")


def load(file):
  try:
    with open(file, encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def job(item):
  """learn: what a drive teaches. again: its turns without the memory and with it."""
  kind, route, segments, file, lines = item
  try:
    if kind == "learn":
      logs = local_rlogs()
      for n in segments:
        if not os.path.exists(gps_path(f"{route}--{n}")) and f"{route}--{n}" in logs:
          read_gps((f"{route}--{n}", logs[f"{route}--{n}"]))
      out = learn((route, segments))[1]
    else:
      r = drive_again((route, segments, {"memory": lines}))
      out = {"turns": [], "latch": None}
      if "now" in r:
        made = [e for e in r["memory"]["events"] if e["event"] == "turn"]
        for a, b in zip(r["now"]["turns"], r["memory"]["turns"], strict=True):
          e = next((e for e in made if e["side"] == a["side"] and a["t"] - 3. <= e["t"] <= a["end"] + 5.), {})
          out["turns"].append({"t": a["t"], "side": a["side"], "scored": a["scored"], "now": a["lead"], "memory": b["lead"], **{k: e.get(k) for k in ("when", "turns", "off", "used")}})
        out["latch"] = r["memory"]["latch"]
    tmp = f"{file}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf8") as f:
      json.dump(out, f, separators=(",", ":"))
    os.replace(tmp, file)
    return route, None
  except Exception as e:
    return route, repr(e)[:300]


def known():
  """({route: its lines}, the jobs of the drives that have not been learned from yet)."""
  os.makedirs(WINDOW_DIR, exist_ok=True)
  code, lines, jobs = code_id(), {}, []
  for route, segments in sorted(available().items(), key=lambda q: -len(q[1])):
    file = stored(route, "learn", f"{code}-{len(segments)}")
    lines[route] = load(file)
    if lines[route] is None:
      jobs.append(("learn", route, segments, file, None))
  return lines, jobs


def again():
  """The drives that came to a corner the memory knew from the drives before: [(route, segments, file, what it knew)]."""
  lines, _ = known()
  code, avail, out, before = code_id(), available(), [], []
  _, tm = module()
  for route in sorted((r for r in lines if lines[r]), key=lambda r: when_of(lines[r])):
    memory = tm.Memory(None)
    memory.set(before)
    corners = [memory.find(*(json.loads(q)[k] for k in ("side", "la", "lo", "h"))) for q in lines[route]]
    if any(c is not None and c.ready for c in corners):
      key = hashlib.sha1("\n".join(before).encode()).hexdigest()[:12]
      out.append((route, avail[route], stored(route, "again", f"{code}-{AGAIN}-{len(avail[route])}-{key}"), list(before)))
    before += lines[route]
  return out


def todo_again():
  return [("again", *q) for q in again() if not os.path.exists(q[2])]


def window(starts=()):
  """What app.py shows. starts: [(when the drive began, its route, the log's time then)], to find the drive of a turn.

  corners: each with its turns, the newest first: where it began against the navigation's point, and for the turns made with the corner known
  already how far off the memory was and how many metres before the turn the signal came, without the memory (now) and with it (memory).
  drives: {route: {turns, latch: the turn signal with the memory on}}. car: what the comma 3 itself wrote down. The corners are the comma 3's
  once they were copied, and until then those of the drives on this PC."""
  _, tm = module()
  copy, (lines, _) = load(COPY), known()
  own = [q for r in sorted((r for r in lines if lines[r]), key=lambda r: when_of(lines[r])) for q in lines[r]]

  class Told(tm.Memory):
    history, forgot = [], []       # (corner, its turns); what it was told to forget

    def _file(self, q):
      corner = self.find(q["side"], q["la"], q["lo"], q["h"])
      super()._file(q)
      if q.get("forget"):
        self.forgot.append({"when": q["when"], "side": q["side"], "why": q["forget"]})
        return
      corner = corner or self.corners[-1]
      kept = next((t for c, t in self.history if c is corner), None)
      if kept is None:
        self.history.append((corner, kept := []))
      kept.append(q)

  memory = Told(None)
  memory.set((copy["corners"].splitlines() if copy else own)[-tm.LINES_MAX:])
  starts = sorted(starts)

  def drive_of(when):
    begin = max((q for q in starts if q[0] <= when + SAME_TURN_S), default=None)
    return {"route": begin[1], "t": round(when - begin[0] + begin[2], 1)} if begin and when - begin[0] < DRIVE_MAX_S else {"route": None, "t": None}

  drives = {route: load(file) or {"turns": [], "latch": None} for route, _, file, _ in again()}
  rows = [(route, q) for route, r in drives.items() for q in r["turns"] if q["when"] is not None]
  told = car_events(copy["log"]) if copy else []
  corners = []
  for c in memory.corners:
    turns = []
    for q in reversed(next(t for x, t in memory.history if x is c)):
      route, r = next(((route, r) for route, r in rows if r["side"] == c.side and abs(r["when"] - q["when"]) <= SAME_TURN_S), (None, None))
      e = next((e for e in told if e["event"] == "turn" and e["side"] == c.side and abs(e["when"] - q["when"]) <= SAME_TURN_S), None)
      # without a row of its own the time is that of the turn's middle, some seconds after it began
      turns.append({"when": q["when"], "nav": q["nav"], **(drive_of(q["when"]) if r is None else {"route": route, "t": r["t"]}),
                    **{k: r and r[k] for k in ("now", "memory", "off", "used", "scored")}, "known": r["turns"] if r else 0, "car": e})
    corners.append({"side": c.side, "la": c.la, "lo": c.lo, "n": len(turns), "spread": round(c.spread, 1), "ready": c.ready, "nav": c.nav, "turns": turns})
  if corners and os.path.exists(mapdata.FILE):
    ground = mapdata.Ground([c.la for c in memory.corners], [c.lo for c in memory.corners])
    for c, road, district in zip(corners, ground.roads([math.radians(c.h) for c in memory.corners]), ground.districts(), strict=True):
      c["road"], c["district"] = road, district
  return {"corners": corners, "drives": drives, "forgot": memory.forgot, "late": LATE_M, "needed": tm.TURNS_NEEDED,
          "from": {"car": True, "time": copy["time"], "mode": copy["mode"], "setting": copy.get("setting", copy["mode"]), "auto": copy.get("auto", [])} if copy else {"car": False}, "car": [e | drive_of(e["when"]) for e in told]}


# *** the comma 3: read only ***

READ = r"""
import json, os, sys
D, P = os.getenv("EQ_LOG", "/data/log/equinox"), os.getenv("EQ_PARAMS", "/data/params/d")
def text(path):
  try:
    with open(path, encoding="utf8", errors="replace") as f: return f.read()
  except OSError: return ""
if text(P + "/IsOnroad").strip() == "1": print(json.dumps({"driving": True})); sys.exit()
names = {"corners": "turn_memory_corners.jsonl", "log": "turn_memory.jsonl", "log1": "turn_memory.jsonl.1", "auto": "auto_switch.json"}
at = lambda n: [os.path.getmtime(D + "/" + n), os.path.getsize(D + "/" + n)] if os.path.exists(D + "/" + n) else None
stamp = [*map(at, names.values()), text(P + "/EquinoxTurnMemory").strip()]
print(json.dumps({"same": True} if stamp == json.loads(KNOWN) else {"stamp": stamp, "mode": stamp[-1], **{k: text(D + "/" + n) for k, n in names.items()}}))
"""


def fetch(host, again=False):
  """Copies what the comma 3 remembers. True: it was another than before. Nothing while the car is driven."""
  known_as = json.dumps(None if again else (load(COPY) or {}).get("stamp"))
  try:
    r = subprocess.run([*device.ssh(host), "python3 -"], input=(f"KNOWN = {known_as!r}\n" + READ).encode(), capture_output=True, timeout=60, check=False,
                       creationflags=device.NO_WINDOW)
    got = json.loads(r.stdout.decode("utf8", "replace").strip().splitlines()[-1])
  except (OSError, subprocess.TimeoutExpired, ValueError, IndexError):
    raise device.DeviceError("콤마3에서 회전 시작 기억을 읽지 못했습니다. 다시 눌러 주세요.") from None
  if got.get("driving"):
    raise device.DeviceError("주행 중입니다. 시동을 끈 뒤에 읽을 수 있습니다.")
  if got.get("same"):
    return False
  os.makedirs(DIR, exist_ok=True)
  setting, mode, auto = settings_of(got["mode"], got["auto"])
  with open(COPY + ".tmp", "w", encoding="utf8") as f:
    json.dump({"time": time.time(), "stamp": got["stamp"], "mode": mode, "setting": setting, "auto": auto, "corners": got["corners"], "log": got["log1"] + got["log"]}, f)
  os.replace(COPY + ".tmp", COPY)
  return True


def settings_of(setting, auto):
  """(the setting EquinoxTurnMemory, what it comes to, [[name, text, state]] of both memories as equinox_auto_switch.py words them)"""
  try:
    state = json.loads(auto)
    lines = [[str(x) for x in q] for q in state["lines"] if len(q) == 3]
    on = state["turns"]["on"] is True
  except (ValueError, KeyError, TypeError):
    lines, on = [], False
  setting = int(setting) if setting in ("0", "1", "2", "3") else 1          # as equinox_turn_memory.read_mode
  return setting, (2 if on else 1) if setting == 3 else setting, lines


def car_events(log):
  """What the car wrote down: the turns it made at a corner it knew, and the corners it forgot."""
  out = []
  for line in log.splitlines():
    try:
      e = json.loads(line)
      if e["event"] == "forgot" or e["event"] == "turn" and e["turns"]:
        out.append({"when": int(e["when"]), **{k: e.get(k) for k in ("event", "side", "off", "said", "used", "turns", "why")}})
    except (ValueError, KeyError, TypeError):
      continue
  return out


def list_corners(lines):
  _, tm = module()
  memory = tm.Memory(None)
  memory.set(lines)
  print(f"모퉁이 {len(memory.corners)}곳, 쓸 수 있는 곳 {sum(c.ready for c in memory.corners)}곳")
  for c in sorted(memory.corners, key=lambda c: -len(c.turns)):
    if len(c.turns) > 1:
      print(f"  {'우회전' if c.side == 'right' else '좌회전'} {len(c.turns)}번, 서로 {c.spread:.1f} m, 내비 지점은 {c.nav:.0f} m 뒤", "" if c.ready else "  (아직 서로 맞지 않음)")


def main():
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  os.makedirs(DIR, exist_ok=True)
  if "--test" in sys.argv:
    test()
    return
  _, learned = learn_all()
  lines = sorted((q for r in learned for q in r[1]), key=lambda q: json.loads(q)["when"])
  with open(os.path.join(DIR, "turn_memory_corners.jsonl"), "w", encoding="utf8", newline="\n") as f:
    f.write("".join(q + "\n" for q in lines))
  list_corners(lines)


if __name__ == "__main__":
  main()
