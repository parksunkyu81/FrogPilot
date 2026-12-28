#!/usr/bin/env python3
"""The places where the driver changes lanes before a turn (frogpilot/controls/lib/equinox_lane_memory.py) on this PC.

  python lane_memory.py                     learn from every drive here -> <cache>/lane_memory/lane_memory_visits2.jsonl, and list the places
  python lane_memory.py --test              drive them again with the car's lane change code: every drive, knowing only the other drives, or only
                                            those before it
  python lane_memory.py --auto              the same with the setting On from the first day: the places switch themselves on, drive after drive
  python lane_memory.py --places [DIR]      list the places of a folder (default <cache>/lane_memory), which ones are ready and approved
  python lane_memory.py --approve N [DIR]   switch place N of that list on at once, in DIR/lane_memory_places.json: only when the owner said so
  python lane_memory.py --off N [DIR]       switch it off: it stays off until --approve
  python lane_memory.py --log FILE          sum up a lane_memory.jsonl that the car wrote

lane_memory_visits2.jsonl and lane_memory_places.json belong in /data/log/equinox/ on the comma 3 (read when it starts). They hold
places the driver goes to: never commit them.
"""
import collections
import importlib
import json
import os
import sys
import time
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import atc_replay
import carcode
import ingest
from atc_inputs import CAR, MODEL, NAV, STATE, Inputs
from config import CACHE, local_rlogs
from drive import Drive, available

DIR = os.path.join(CACHE, "lane_memory")
STATE_COLUMN = 3           # of atc_replay.run's model answers: the lane change state
PUSHES = ("pushes as driven", "pushes taken away")
DELAY_FRAMES = 3           # the thread, equinoxNavi at 10 Hz, modeld
C, N, S, M = ({k: i for i, k in enumerate(x)} for x in (CAR, NAV, STATE, MODEL))


# *** GPS with its accuracy, which the other caches leave out ***

def gps_path(seg):
  return os.path.join(DIR, "gps_v2", seg + ".npy")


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
  np.save(gps_path(seg), np.array(out, float).reshape(-1, 7))
  return seg


class _Line:
  __slots__ = ("y",)

  def __init__(self, y):
    self.y = y


def samples(route, segments, x=None):
  """One sample per modelV2, as equinox_lane_memory.read_sample gives it on the car. x: the drive's Inputs, if they are there already."""
  x, d = x or Inputs(route, segments), Drive(route, segments)
  if not x.ok or not d.ok or not len(x.nav_t):
    return
  files = [gps_path(f"{route}--{n}") for n in segments]
  gps = np.vstack([np.load(f) for f in files if os.path.exists(f)] or [np.zeros((0, 7))])
  gps = gps[np.argsort(gps[:, 0])]
  last = lambda t: np.searchsorted(t, x.model_t, side="right") - 1
  car, nav, fix, cur = np.maximum(last(x.car_t), 0), last(x.nav_t), last(gps[:, 0]), np.maximum(last(d.t), 0)
  curvature = d["c"]
  for i, t in enumerate(x.model_t):
    c, g, p, q = x.car[car[i]], x.geometry[i], x.probs[i], x.state[i]
    n = x.nav[nav[i]] if nav[i] >= 0 and t - x.nav_t[nav[i]] < .5 else None
    f = gps[fix[i]] if fix[i] >= 0 else None
    yield SimpleNamespace(
      t=float(t), when=int((d.wall or 0) + t), v=float(c[C["v"]]), curvature=float(curvature[cur[i]]), left=bool(c[C["lb"]]), right=bool(c[C["rb"]]),
      left_bsm=bool(c[C["lbs"]]), right_bsm=bool(c[C["rbs"]]), pressed=bool(c[C["pressed"]]),
      torque=float(c[C["torque"]]), lat_active=bool(q[S["lat"]]),
      lane_change=int(x.model[i, M["lc_state"]]), lines=[_Line(g[33 * k:33 * k + 33]) for k in range(4)], probs=[float(a) for a in p[:4]],
      edges=[_Line(g[33 * k:33 * k + 33]) for k in (4, 5)], atc_type=x.atc_type[nav[i]] if n is not None else "",
      info=int(n[N["info"]]) if n is not None else 0, dist=float(n[N["dist"]]) if n is not None else 0.,
      gps=None if f is None else SimpleNamespace(t=float(f[0]), la=float(f[1]), lo=float(f[2]), error=float(f[3]), ok=bool(f[4]), speed=float(f[5]), bearing=float(f[6])))


def module(rev=carcode.NOW):
  code = carcode.load(rev)
  return code, importlib.import_module("openpilot.frogpilot.controls.lib.equinox_lane_memory")


def learn(item):
  """What one drive teaches: (route, its visits as lines, frames, mean and longest time of a frame [s])."""
  ingest.low_priority()
  _, lm = module()
  lane, took = lm.LaneMemory(None), []
  for s in samples(*item):
    start = time.perf_counter()
    lane.update(s)
    took.append(time.perf_counter() - start)
  return item[0], [v.dump() for v in lane.memory.visits], len(took), sum(took) / max(len(took), 1), max(took, default=0.)


class Everywhere:
  """For the test: every ready place is approved."""

  def __init__(self):
    self.known = {}

  def find(self, place):
    return self.known.setdefault(id(place), {"on": True, "place": place})

  def switch_off(self, r, why, moves):
    r["on"] = False

  def score(self, place, right):
    return 0

  def earned(self, place):
    return False

  def save(self):
    pass


def _alone(x):
  """The drive with every push toward the turn taken away while the blinker is on for it."""
  want = np.array([1 if a.startswith(("atc left", "turn left")) else -1 if a.startswith(("atc right", "turn right")) else 0 for a in x.atc_type])
  nav = np.searchsorted(x.nav_t, x.car_t, side="right") - 1
  want = np.where(nav >= 0, want[np.maximum(nav, 0)], 0)
  toward = (want != 0) & (x.car[:, C["lb"]] - x.car[:, C["rb"]] == want) & (x.car[:, C["torque"]] * want > 0)
  x.car[toward, C["torque"]] = 0
  x.car[toward, C["pressed"]] = 0


KINDS = ("lane", "lane", "turn", "memory")     # equinoxAtcPromptKind


def _runs(key):
  """(first, last + 1, value) of each stretch where key is not 0."""
  cut = np.flatnonzero(np.diff(key)) + 1
  return [(a, b, int(key[a])) for a, b in zip([0, *cut], [*cut, len(key)], strict=True) if len(key) and key[a]]


def boxes(x, m):
  """The notices of a remembered place: [(from, seconds, 1 left / 2 right)]"""
  shown = np.where(m.plan[:, 1] == 3, m.plan[:, 0], 0)
  return [(round(float(x.plan_t[a]), 2), round(float(x.plan_t[b - 1] - x.plan_t[a]), 2), side) for a, b, side in _runs(shown)]


def voices(x, m):
  """Every voice of the navigation: [(time, what)]"""
  asked = np.where(m.spoken, m.plan[:, 1].astype(int) + 1, 0)
  out = [(round(float(x.plan_t[a]), 2), KINDS[k - 1]) for a, _, k in _runs(asked)]
  return sorted(out + [(round(float(x.plan_t[a]), 2), "slow") for a, _, _ in _runs((m.plan[:, 4] > 0).astype(int))])


def drive_again(item):
  """One drive through the car's lane change code, with the memory of other drives and without it. cases: {name: (visits, moves needed)}.
  Pushes: as they were, and with those toward the turn taken away."""
  ingest.low_priority()
  route, segments, cases = item
  code, lm = module()
  out = {"route": route}
  x = Inputs(route, segments)
  for pushes in PUSHES:
    if pushes != PUSHES[0]:
      _alone(x)
    s = list(samples(route, segments, x))
    if not s:
      return out
    now = None
    for name, (lines, need) in cases.items():
      lm.MOVES_READY = need

      def fresh(lines=lines):
        events = []
        lane = lm.LaneMemory(None, log=lambda line: events.append(json.loads(line)), mode=lm.ON)
        lane.memory.set([lm.Visit.load(q) for q in lines])
        lane.memory.add = lambda visit: None             # it was told what to know
        lane.approvals = Everywhere()
        return lane, events

      lane, events = fresh()
      for q in s:
        lane.update(q)
      if not any(e["event"] in ("start", "notice") for e in events):  # nothing goes out whatever the lane change does: the same drive
        out[f"{name}, {pushes}"] = {"events": events, "boxes": [], "voices": [], "now": [], "new": [], "turn_frames": 0, "latch_frames": 0, "moving": 0, "frames": len(s)}
        continue
      now, moving = now or atc_replay.run(x, code), np.zeros(len(s), bool)
      lane, events = fresh()
      late = collections.deque([(0, 0)] * DELAY_FRAMES)

      def memory(i, state, lane=lane, late=late, moving=moving, s=s):
        s[i].lane_change = state
        lane.update(s[i])
        moving[i] = lane.moving
        late.append((lane.go, lane.ahead))
        return late.popleft()

      new = atc_replay.run(x, code, memory=memory)
      state = lambda m: m.model[:, STATE_COLUMN]
      starts = lambda m: [round(float(x.model_t[i]), 2) for i in np.flatnonzero((state(m)[1:] == 2) & (state(m)[:-1] != 2)) + 1]
      turn = lambda m: np.where(np.isin(m.model[:, 0], (1, 2)), m.model[:, 0], 0)
      out[f"{name}, {pushes}"] = {"events": events, "boxes": boxes(x, new), "voices": voices(x, new), "now": starts(now), "new": starts(new), "turn_frames": int((turn(now) != turn(new)).sum()),
                                  "latch_frames": int((now.model[:, 1] != new.model[:, 1]).sum()), "moving": int(moving.sum()), "frames": len(s)}
  return out


def pool(fn, items, size):
  """In parallel, the longest drives first."""
  with Pool(size) as p:
    return sorted(p.imap_unordered(fn, sorted(items, key=lambda q: -len(q[1])), chunksize=1), key=lambda r: r["route"] if isinstance(r, dict) else r[0])


def places(lm, folder):
  memory, approvals = lm.Memory(os.path.join(folder, lm.VISITS_PATH.replace("\\", "/").split("/")[-1])), lm.Approvals(os.path.join(folder, "lane_memory_places.json"))
  memory.load()
  approvals.load()
  found = [p for q in memory.places for p in q]
  return sorted(found, key=lambda p: (not p.ready, -p.counts[lm.MOVED], p.side, float(p.where["s"][0]))), approvals, memory


def list_places(lm, folder):
  found, approvals, memory = places(lm, folder)
  print(f"{len(memory.visits)} approaches, {len(memory.turns)} turns, {len(found)} places; approved: {sum(bool(r.get('on')) for r in approvals.list)}")
  for n, p in enumerate(found):
    r = approvals.find(p)
    print(f"{n:3} {'우회전' if p.side == 'right' else '좌회전'} {-p.where['s'].max():4.0f}~{-p.where['s'].min():.0f} m 앞 {dict(p.counts)}",
          "준비됨" if p.ready else "", "변경이 필요 없는 자리" if p.needless else "", "" if r is None else "켜짐" if r.get("on") else "직접 끔" if r.get("off") == lm.OWNER else f"차가 끔({r['off']})" if r.get("off") else f"연속 맞음 {r.get('right', 0)}/{lm.RIGHT_NEEDED}")


def show(events):
  """What the car wrote."""
  for side, name in (("left", "좌회전"), ("right", "우회전")):
    e = [q for q in events if q.get("side") == side]
    turns = [q for q in e if q["event"] == "turn"]
    c = collections.Counter(w["is"] for q in turns for w in q["starts"])
    print(f"{name}: 시작 {sum(q['event'] == 'start' for q in e)} (차에 보냄 {sum(q['event'] == 'start' and q['sent'] for q in e)}), 맞음 {c['right']}, 너무 이름 {c['early']}, "
          f"늦음 {c['late']}, 틀림 {c['wrong']}, 자리를 지났지만 시작 안 함 {sum(q['event'] == 'pass' for q in e)}, 스스로 켜짐 {sum(q['event'] == 'approved' for q in e)}, 꺼짐 {sum(q['event'] == 'off' for q in e)}")


def test():
  with open(os.path.join(DIR, "learned.json"), encoding="utf8") as f:
    learned = json.load(f)
  when = {r: min((json.loads(q)["when"] for q in v), default=0) for r, v in learned.items()}
  avail, items = available(), []
  for r in sorted(avail):
    known = lambda past, r=r: [q for o in sorted(learned) if o != r and (not past or when[o] < when[r]) for q in learned[o]]
    items.append((r, avail[r], {f"{what}, moves >= {need}": (known(past), need) for past, what in ((False, "other drives known"), (True, "earlier drives known")) for need in (3, 2)}))
  results = [r for r in pool(drive_again, items, 8) if len(r) > 1]
  name = os.path.join(DIR, "test.json")
  with open(name, "w", encoding="utf8") as f:
    json.dump(results, f)
  for case in [k for k in results[0] if k != "route"]:
    q = [(r["route"][:8], r[case]) for r in results]
    c = collections.Counter(w["is"] for _, r in q for e in r["events"] if e["event"] == "turn" for w in e["starts"])
    print(f"== {case}: {len(q)} drives, {dict(c)}, sent {sum(e['event'] == 'start' and e['sent'] for _, r in q for e in r['events'])}; lane changes of the drives with a start "
          f"{sum(len(r['now']) for _, r in q)} -> {sum(len(r['new']) for _, r in q)}; frames with another turn desire {sum(r['turn_frames'] for _, r in q)}, turn latch "
          f"{sum(r['latch_frames'] for _, r in q)} of {sum(r['frames'] for _, r in q)}")
    seen = [(route, b, [(round(t - b[0], 1), w) for t, w in r["voices"] if -6. < t - b[0] < b[1] + 8.]) for route, r in q for b in r["boxes"]]
    print(f"   notices {len(seen)}")
    for route, (t, long, side), near in seen:
      print(f"     {route} at {t} for {long} s, side {side}; voices from its start [s]: {near}")
    for route, r in q:
      e = r["events"]
      if any(k["event"] == "start" for k in e):
        print("  ", route, "started", [(k["t"], k["dist"], k["sent"], k["changing"]) for k in e if k["event"] == "start"], "was", [w for k in e if k["event"] == "turn" for w in k["starts"]],
              "off", [(k["t"], k.get("why")) for k in e if k["event"] in ("off", "not_started")], "changes gone", sorted(set(r["now"]) - set(r["new"])), "new", sorted(set(r["new"]) - set(r["now"])))
  print(name)


def auto_case(item):
  """The drives in the order they were made, one list of places all the way. A place is scored against what the driver
  and the car really did in the log; from a start that was sent to the turn, against what the car's code does in the replay."""
  ingest.low_priority()
  title, drives, need, taken = item
  code, lm = module()
  lm.MOVES_READY = need
  approvals, rows = lm.Approvals(None), []
  for route, segments, lines in drives:
    x = Inputs(route, segments)
    if taken:
      _alone(x)
    s, events = list(samples(route, segments, x)), []
    if not s:
      continue
    before = [dict(r) for r in approvals.list]

    def fresh(lines=lines, events=events):
      lane = lm.LaneMemory(None, log=lambda line: events.append(json.loads(line)), mode=lm.ON)
      lane.memory.set([lm.Visit.load(q) for q in lines])
      lane.approvals = approvals
      return lane

    lane = fresh()
    late = collections.deque([(0, 0)] * DELAY_FRAMES)

    def memory(i, state, lane=lane, late=late, s=s, events=events):
      last = next((e for e in reversed(events) if e["event"] in ("turn", "no_turn") or e["event"] == "start" and e["sent"]), None)
      if last is not None and last["event"] == "start":
        s[i].lane_change = state
      lane.update(s[i])
      late.append((lane.go, lane.ahead))
      return late.popleft()

    new = atc_replay.run(x, code, memory=memory)
    now = atc_replay.run(x, code) if any(e.get("sent") for e in events) else new      # nothing went out: the same drive
    state = lambda m: m.model[:, STATE_COLUMN]
    starts = lambda m: [round(float(x.model_t[i]), 2) for i in np.flatnonzero((state(m)[1:] == 2) & (state(m)[:-1] != 2)) + 1]
    turn = lambda m: np.where(np.isin(m.model[:, 0], (1, 2)), m.model[:, 0], 0)
    rows.append({"route": route, "events": events, "on_before": sum(bool(r["on"]) for r in before), "on": sum(bool(r["on"]) for r in approvals.list),
                 "now": starts(now), "new": starts(new), "turn_frames": int((turn(now) != turn(new)).sum()), "voices": voices(x, new), "boxes": boxes(x, new)})
  return {"route": title, "rows": rows}


def auto():
  with open(os.path.join(DIR, "learned.json"), encoding="utf8") as f:
    learned = json.load(f)
  with open(os.path.join(DIR, "test.json"), encoding="utf8") as f:
    tested = json.load(f)
  when = {r: min((json.loads(q)["when"] for q in v), default=0) for r, v in learned.items()}
  avail, items = available(), []
  order = sorted((r for r in learned if learned[r] and r in avail), key=when.get)
  # only the drives in which a ready place was met (--test): in the others nothing is counted and nothing goes out
  met = {r["route"] for r in tested for k, q in r.items() if k != "route" and any(e["event"] in ("start", "notice") for e in q["events"])}
  for need in (3, 2):
    for past in (True, False):
      known = lambda r, past=past: [q for o in order if o != r and (not past or when[o] < when[r]) for q in learned[o]]
      for taken in (False, True):
        items.append((f"{'earlier' if past else 'other'} drives known, moves >= {need}, {PUSHES[taken]}", [(r, avail[r], known(r)) for r in order if r in met], need, taken))
  results = pool(auto_case, items, 8)
  with open(os.path.join(DIR, "auto.json"), "w", encoding="utf8") as f:
    json.dump(results, f)
  for r in results:
    e = [(q["route"][:8], k) for q in r["rows"] for k in q["events"]]
    c = collections.Counter((w["is"], "row" in w) for _, k in e if k["event"] == "turn" for w in k["starts"])
    print(f"== {r['route']}: {len(r['rows'])} drives; only written down {dict((k, n) for (k, s), n in c.items() if s)}, sent or on {dict((k, n) for (k, s), n in c.items() if not s)}, "
          f"approved {sum(k['event'] == 'approved' for _, k in e)}, sent {sum(k['event'] == 'start' and k['sent'] for _, k in e)}, off {[(a, k['why']) for a, k in e if k['event'] == 'off']}, "
          f"other turn desire {sum(q['turn_frames'] for q in r['rows'])}")
    for route, k in e:
      if k["event"] in ("start", "approved", "off", "not_started", "no_turn") or k["event"] == "turn" and k["starts"]:
        print("    ", route, k["event"], k.get("side"), {a: k[a] for a in ("dist", "sent", "changing", "starts", "changed", "why", "moved") if a in k})


def main():
  arg = sys.argv[1:]
  if "--auto" in arg:
    auto()
    return
  if "--log" in arg:
    with open(arg[arg.index("--log") + 1], encoding="utf8") as f:
      show([json.loads(line) for line in f if line.endswith("}\n")])
    return
  if "--test" in arg:
    test()
    return
  if "--places" in arg or "--approve" in arg or "--off" in arg:
    _, lm = module()
    rest = [a for a in arg if not a.startswith("--")]
    folder = next((a for a in rest if os.path.isdir(a)), DIR)
    if "--approve" in arg:
      found, approvals, _ = places(lm, folder)
      place = found[int(next(a for a in rest if a.isdigit()))]
      if not place.ready:
        sys.exit("이 자리는 아직 준비되지 않았습니다")
      if not approvals.approve(place):
        sys.exit("꺼진 자리입니다. 직접 두 번 더 옮긴 뒤에 다시 승인할 수 있습니다")
    if "--off" in arg:
      found, approvals, _ = places(lm, folder)
      approvals.owner_off(found[int(next(a for a in rest if a.isdigit()))])
    list_places(lm, folder)
    return
  os.makedirs(os.path.join(DIR, "gps_v2"), exist_ok=True)
  logs, avail = local_rlogs(), available()
  todo = [(f"{r}--{n}", logs[f"{r}--{n}"]) for r, s in avail.items() for n in s if f"{r}--{n}" in logs and not os.path.exists(gps_path(f"{r}--{n}"))]
  if todo:
    print(len(todo), "segments without GPS here: reading them", flush=True)
    with Pool(5) as p:
      for _ in p.imap_unordered(read_gps, todo, chunksize=4):
        pass
  got = pool(learn, list(avail.items()), 8)
  with open(os.path.join(DIR, "learned.json"), "w", encoding="utf8") as f:
    json.dump({r: v for r, v, *_ in got}, f)
  _, lm = module()
  lines = sorted((q for _, v, *_ in got for q in v), key=lambda q: json.loads(q)["when"])
  with open(os.path.join(DIR, "lane_memory_visits2.jsonl"), "w", encoding="utf8", newline="\n") as f:
    f.write("".join(q + "\n" for q in lines))
  frames = sum(n for _, _, n, _, _ in got)
  print(f"{len(got)} drives, {frames} frames, {sum(n * m for _, _, n, m, _ in got) / max(frames, 1) * 1e3:.3f} ms each, longest {max(w for *_, w in got) * 1e3:.1f} ms")
  list_places(lm, DIR)


if __name__ == "__main__":
  main()
