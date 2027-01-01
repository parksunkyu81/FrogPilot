#!/usr/bin/env python3
"""Equinox replay: watch the car drive itself again on this PC, with the total drive quality score.

  run.bat                 open the program window
  python app.py --no-window [--port 8765]

Serves only to this PC (127.0.0.1). Reads the logs, writes only to the replay cache. The one exception is an AI fix the owner applies
(fix.py): it changes car code in the working folder, and goes on to GitHub and the comma 3 when the owner wants that (ship.py).
"""
import argparse
import asyncio
import gzip
import json
import os
import re
import subprocess
import sys
import threading
import time
from multiprocessing import Pool, freeze_support

import numpy as np
from aiohttp import web

import analysis
import atc_inputs
import brake_places
import carcode
import cases
import causes
import device
import dpf_history
import fix
import health
import ingest
import judge
import limits
import mapdata
import problems
import rating
import rerun
import score
import sync
import trip
import turn_memory
import why
from config import CACHE, HERE, ROUTE_RE, SEGMENT_RE, local_videos
from drive import COL, Drive, available

STEP = 5                    # the graphs get every 5th sample (10 Hz)
NONE = -32768
VIDEO_W = 526               # qcamera width
CAR_HALF_WIDTH = 0.9        # [m] the drawn path
RADAR_TO_CAMERA = 1.52      # [m] the lead distance is measured from the bumper
NEAR = 4.                   # [m] nothing is drawn closer than this
GRAPH = ["v", "v_set", "cap", "atc_target", "wheel", "dc", "c", "a", "accel_cmd", "lat", "long", "brake", "gas", "pressed", "lb", "rb",
         "latch", "desire", "info", "dist", "lead", "lead_d", "lead_v", "lead_y", "prompt", "tq"]


# *** overlay ***

def rotation(roll, pitch, yaw):
  cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
  return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @
          np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def camera(meta):
  focal, w, h = meta["intrinsics"]
  k = VIDEO_W / w
  intrinsics = np.array([[focal * k, 0, w * k / 2], [0, focal * k, h * k / 2], [0, 0, 1]])
  view = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.]])       # road frame (forward, right, down) -> camera frame
  return intrinsics @ view @ rotation(*meta.get("rpy", [0., 0., 0.]))


def project(matrix, x, y, z):
  """Pixels in tenths, (..., 2) int16. NONE where a point is behind or too close."""
  q = np.stack([x, y, z], -1) @ matrix.T
  ok = (x > NEAR) & (q[..., 2] > 1.)
  p = q[..., :2] / np.where(ok, q[..., 2], 1.)[..., None] * 10.
  return np.where(ok[..., None], np.clip(p, -32000, 32000), NONE).astype(np.int16)


def overlay(f):
  """Lines of every video frame: path left, path right, 4 lane lines, 2 road edges; 33 points each."""
  meta, index = f["meta"], f["video_model"]
  g = f["geom"][np.clip(index, 0, None)].astype(np.float32) / 100.
  g = g.reshape(len(index), 15, 33)
  matrix, height = camera(meta), meta.get("height", 1.22)
  lane_x = np.broadcast_to(f["lane_x"], (len(index), 33))
  lines = [project(matrix, g[:, 0], g[:, 1] + s * CAR_HALF_WIDTH, g[:, 2] + height) for s in (-1, 1)]
  lines += [project(matrix, lane_x, g[:, 3 + 2 * i], g[:, 4 + 2 * i]) for i in range(6)]
  out = np.stack(lines, 1)                                   # frame, line, point, xy
  out[index < 0] = NONE

  # the car ahead: x, y and the size of one metre there, all in tenths of a pixel
  lead = np.full((len(index), 3), NONE, np.int16)
  i = np.clip(np.searchsorted(f["t"], f["frame_t"][np.clip(index, 0, None)], side="right") - 1, 0, None)
  on, d, y = (f["m"][i, COL[k]] for k in ("lead", "lead_d", "lead_y"))
  x = d + RADAR_TO_CAMERA
  z = np.array([np.interp(a, p, q) for a, p, q in zip(x, g[:, 0], g[:, 2], strict=True)]) + height
  a, b = project(matrix, x, -y, z), project(matrix, x, -y + 1., z)      # yRel > 0 = left
  ok = (on > 0) & (index >= 0) & (a[:, 0] != NONE) & (b[:, 0] != NONE)
  lead[ok] = np.c_[a, b[:, 0] - a[:, 0]][ok]
  prob = f["probs"][np.clip(index, 0, None)].copy()
  prob[index < 0] = 0
  return out, prob, lead


# *** background work ***

class Work:
  """Reads new logs and keeps the scores up to date; the window shows how far it is."""
  def __init__(self):
    self.state = {"step": "시작", "done": 0, "total": 0, "busy": True, "error": None, "health": 0}      # health: goes up when the state of the car was looked at
    self.results, self.atc = [], {}
    self.memory = None          # turn_memory.window()
    self.memory_state = {"busy": False, "error": None}
    self.ratings = rating.last()             # {route: the driver's stars, and what the drive had more of than others}
    self.brakes = brake_places.last()        # brake_places.window(): the one from before until the drives are looked through
    self.version = 0
    self.lock = threading.Lock()
    self.again = False          # asked for (again) since the last look at the logs
    self.stale = set()          # segments whose log was replaced by a longer one

  def start(self):
    self.again = True
    threading.Thread(target=self.run, daemon=True).start()

  def arrived(self, replaced):
    """A drive came in from the comma 3."""
    self.stale |= replaced
    self.start()

  def rated(self):
    """The comma 3 had a new or another rating: the stars at once, the comparison when it is worked out."""
    self.ratings = rating.last()
    self.version += 1
    self.start()

  def run(self):
    while self.again:
      if not self.lock.acquire(blocking=False):
        return                  # the thread that is at it sees again when it is done
      try:
        self.again = False
        self.once()
      finally:
        self.lock.release()

  def once(self):
    try:
      stale, self.stale = self.stale, set()
      sync.forget(stale)
      self.state.update(busy=True, error=None, step="점수 계산", done=0, total=0)
      self.update()
      jobs = ingest.todo()
      self.state.update(step="새 로그 읽기", total=len(jobs))
      if jobs:
        failed = []
        with Pool(5, initializer=ingest.low_priority) as pool:
          for i, (seg, err) in enumerate(pool.imap_unordered(ingest.ingest, jobs), 1):
            self.state["done"] = i
            if err:
              failed.append(f"{seg}: {err}")
        self.state.update(step="점수 계산", done=0, total=0)
        self.update()
        if failed:
          self.state["error"] = f"읽지 못한 구간 {len(failed)}개. 첫 번째: {failed[0]}"
      self.health()                 # first: a problem of the car is told at once
      self.check_atc()
      self.compare_ratings()
      self.trips()
      self.dpf()
      self.turn_memory()
      self.brake_places()
    except Exception as e:
      self.state["error"] = repr(e)[:300]
    finally:
      self.state.update(busy=False, step="완료")
      watch.wake.set()              # the code of the working folder may be another one

  def update(self):
    self.results = score.score_all()
    self.version += 1

  def compare_ratings(self):
    """What the rated drives had more of than others. After the turns: they count, too."""
    found = rating.work(self.results, self.atc, lambda done, total: self.state.update(step="운전자 평가 비교", done=done, total=total))
    if found != self.ratings:
      self.ratings = found
      self.version += 1

  def trips(self):
    """The trip summaries, so that a drive opens with its own at once."""
    jobs = trip.todo()
    if not jobs:
      return
    self.state.update(step="운행 요약 계산", done=0, total=len(jobs))
    with Pool(trip.PROCESSES, initializer=ingest.low_priority) as pool:
      for i, (name, err) in enumerate(pool.imap_unordered(trip.job, jobs), 1):
        self.state["done"] = i
        if err:
          self.state["error"] = f"운행 요약 실패 {name}: {err}"

  def health(self):
    """Tires, oil, battery, trouble codes and so on of every drive."""
    jobs = health.todo()
    if jobs:
      self.state.update(step="차량 상태 읽기", done=0, total=len(jobs))
      with Pool(health.PROCESSES, initializer=ingest.low_priority) as pool:
        for i, (name, err) in enumerate(pool.imap_unordered(health.job, jobs), 1):
          self.state["done"] = i
          self.state["health"] += name == jobs[0][0]        # the newest drive: do not wait for the old ones
          if err:
            self.state["error"] = f"차량 상태 읽기 실패 {name}: {err}"
    self.state["health"] += 1

  def dpf(self):
    """The state of the car during every regeneration of the particulate filter. After the trips: they know when a drive was."""
    errors = dpf_history.work(lambda done, total: self.state.update(step="DPF 재생 기록 읽기", done=done, total=total))
    if errors:
      self.state["error"] = f"DPF 재생 기록 읽기 실패 {len(errors)}번. 첫 번째: {errors[0]}"

  def turn_memory(self):
    """Where the turns began, drive by drive, and the drives that came to a known corner again with the memory."""
    for step, jobs in (("회전 위치 기억 읽기", lambda: turn_memory.known()[1]), ("회전 위치 기억 확인", lambda: self.apart(turn_memory.todo_again))):
      jobs = jobs()
      if not jobs:
        continue
      self.state.update(step=step, done=0, total=len(jobs))
      with Pool(judge.PROCESSES, initializer=ingest.low_priority) as pool:
        for i, (name, err) in enumerate(pool.imap_unordered(turn_memory.job, jobs), 1):
          self.state["done"] = i
          if err:
            self.state["error"] = f"{step} 실패 {name}: {err}"
    self.remember()

  def brake_places(self):
    """Where the driver brakes, drive by drive, and the pin the car shows for it."""
    found = brake_places.window(lambda step, done, total: self.state.update(step=step, done=done, total=total))
    if self.brakes is None or self.brakes["key"] != found["key"]:
      self.brakes = found
      self.version += 1

  @staticmethod
  def apart(work, *args):
    """In a process of its own, with the car's code as it is now."""
    with Pool(1, initializer=ingest.low_priority) as pool:
      return pool.apply(work, args)

  def remember(self):
    self.memory = self.apart(turn_memory.window, [(r["start"], r["route"], r.get("t0") or 0.) for r in self.results if r["start"]])
    self.version += 1

  def read_memory(self, host=None):
    """Takes along what the comma 3 remembers. host: known from a quiet look, which leaves no error behind."""
    if self.memory_state["busy"]:
      return
    self.memory_state = {"busy": True, "error": None}
    quiet, error = host is not None, None
    try:
      if host is None:
        found = device.find()
        if not found:
          raise device.DeviceError("콤마3를 찾지 못했습니다. 켜져 있고 이 PC와 같은 네트워크에 있는지 확인해 주세요.")
        host = found["host"]
      if turn_memory.fetch(host, again=not quiet) and self.memory is not None:
        self.remember()
    except device.DeviceError as e:
      error = None if quiet else str(e)
    finally:
      self.memory_state = {"busy": False, "error": error}

  def check_atc(self):
    """Runs the car's ATC code on the drives that have no verdicts yet, or whose verdicts come from an older working folder."""
    for step, module, reader in (("ATC 입력 읽기", atc_inputs, atc_inputs.job), ("ATC 검사", judge, judge._job)):
      jobs = module.todo()
      if not jobs:
        continue
      self.state.update(step=step, done=0, total=len(jobs))
      with Pool(judge.PROCESSES, initializer=ingest.low_priority) as pool:
        for i, (name, err) in enumerate(pool.imap_unordered(reader, jobs), 1):
          self.state["done"] = i
          if err:
            self.state["error"] = f"{step} 실패 {name}: {err}"
    self.atc = {}
    for route, segments in available().items():
      if judge.ready(route, segments):
        found = judge.summary(route, segments)
        if found:
          self.atc[route] = found
    self.version += 1


work = Work()
jobs = fix.Jobs()
asking = why.Ask()
analysing = analysis.Ask(lambda: list_changed())
comma = sync.Sync(work.arrived, work.rated)
LOOK = 180.                 # [s] between two quiet looks for new drives


def look_out():
  """Tells the window when the comma 3 is near and has drives this PC does not."""
  while True:
    comma.check(search=False)
    if comma.state["host"] and not comma.state["driving"]:
      work.read_memory(comma.state["host"])
    time.sleep(LOOK)


# *** requests ***

def packed(data, content_type="application/json"):
  if not isinstance(data, bytes):
    data = json.dumps(data, ensure_ascii=False, separators=(",", ":")).encode()
  return web.Response(body=gzip.compress(data, 1), content_type=content_type, headers={"Content-Encoding": "gzip"})


def checked(pattern, value):
  if not pattern.fullmatch(value):
    raise web.HTTPNotFound()
  return value


async def drives(_):
  have = set()
  for seg in local_videos():
    have.add(seg.rsplit("--", 1)[0])
  small = [{k: v for k, v in r.items() if k not in ("windows",)} | {"video": r["route"] in have, "atc": brief(work.atc.get(r["route"])),
                                                                           "rating": work.ratings.get(r["route"]), "analysed": analysing.has(r["route"])}
           for r in work.results]
  return packed({"version": work.version, "state": work.state, "drives": small,
                 "parts": {k: {"name": n, "weight": w} for k, (n, w, _) in score.PARTS.items()},
                 "metrics": {k: {"unit": u, "name": n} for k, (u, n) in score.METRICS.items()}})


def brief(a):
  return a and {k: a[k] for k in ("count", "changed", "low")}


async def atc_all(_):
  """Every turn of every drive, for the table."""
  labels = {r["route"]: r for r in work.results}
  out = []
  for route, a in work.atc.items():
    r = labels.get(route)
    if r and a["turns"]:
      out.append({"route": route, "label": r["label"], "start": r["start"], **{k: a[k] for k in ("git", "t0", "match", "low", "turns")}})
  return packed({"code": carcode.code_id(carcode.NOW), "drives": sorted(out, key=lambda x: -(x["start"] or 0)), "items": judge.ITEMS, "verdicts": judge.VERDICTS})


trying = threading.Lock()


def try_settings(route, segments, settings):
  with trying:
    if not os.path.exists(judge.result_path(route, carcode.code_id(carcode.NOW), settings)):
      with Pool(1, initializer=ingest.low_priority) as pool:              # the car's code is loaded in a process of its own
        _, err = pool.apply(judge._job, ((route, segments, [carcode.NOW], settings),))
      if err:
        raise RuntimeError(err)
    return judge.summary(route, segments, settings, lanes=True)


async def atc(request):
  """?turn_speed=20&turn_end=3&decel=25 runs the working folder with other settings."""
  route = checked(ROUTE_RE, request.match_info["route"])
  segments = available().get(route)
  if not segments or not judge.ready(route, segments):
    raise web.HTTPNotFound()
  limits, settings = {"turn_speed": (10, 60), "turn_end": (0, 30), "decel": (10, 35)}, {}
  for k, v in request.query.items():
    if k not in limits or not v.isdigit() or not limits[k][0] <= int(v) <= limits[k][1]:
      raise web.HTTPBadRequest()
    settings[k] = int(v)
  if settings:
    return packed(await asyncio.to_thread(try_settings, route, segments, settings))
  return packed(await asyncio.to_thread(judge.summary, route, segments, None, True))


summing = threading.Lock()


def trip_data(route):
  with summing:
    return trip.summary(route)


async def trip_one(request):
  data = await asyncio.to_thread(trip_data, checked(ROUTE_RE, request.match_info["route"]))
  if data is None:
    raise web.HTTPNotFound()
  return packed(data)


async def trip_history(request):
  """?price=1785: won per liter for the drives that do not know theirs."""
  price = request.query.get("price", "0")
  if not price.isdigit() or int(price) > 9999:
    raise web.HTTPBadRequest()
  return packed(await asyncio.to_thread(trip.sums, int(price)))


async def car_health(_):
  return packed(await asyncio.to_thread(health.summary))


async def dpf_list(_):
  return packed(await asyncio.to_thread(dpf_history.summary))


async def car_seen(request):
  """The problems the owner has confirmed: {"tire0": 1, "code:31:U026A": 1}."""
  data = await request.json()
  if not (isinstance(data, dict) and len(data) <= 200 and all(re.fullmatch(r"[\w:-]{1,40}", k) and v in (1, 2) for k, v in data.items())):
    raise web.HTTPBadRequest()
  return web.json_response(await asyncio.to_thread(health.seen, data))


async def memory(_):
  """The corners the car remembers, and the turns made there (turn_memory.window()). null: not worked out yet."""
  return packed(work.memory)


async def memory_read(_):
  threading.Thread(target=work.read_memory, daemon=True).start()
  return web.json_response({"ok": True})


async def brakes(request):
  """The brakes one drive saved, its pins, and the places all drives add up to. 404: not worked out yet."""
  route, found = checked(ROUTE_RE, request.match_info["route"]), work.brakes
  if found is None:
    raise web.HTTPNotFound()
  return packed({"drive": found["drives"].get(route), "places": found["places"]})


# *** map ***

async def map_tile(request):
  level, x, y = (int(request.match_info[k]) for k in ("level", "x", "y"))
  data = await asyncio.to_thread(mapdata.tile, level, x, y)
  if data is None:
    raise web.HTTPNotFound()
  response = packed(data)
  response.headers["Cache-Control"] = "max-age=86400"
  return response


async def places(request):
  route = checked(ROUTE_RE, request.match_info["route"])
  segments = available().get(route)
  if not segments:
    raise web.HTTPNotFound()
  return packed(await asyncio.to_thread(mapdata.places, route, segments))


async def state(_):
  return web.json_response({"version": work.version, "state": work.state, "sync": comma.state, "limits": watch.state, "memory": work.memory_state})


async def sync_do(request):
  """check: look for the comma 3 and what is new there. start {"count": 5 or null}: bring the newest drives. stop."""
  what = request.match_info["what"]
  if what == "stop":
    comma.stop()
  elif comma.state["step"] == "idle":
    count = (await request.json()).get("count") if what == "start" else None
    if count is not None and not (type(count) is int and count > 0):
      raise web.HTTPBadRequest()
    comma.state.update(step="checking", error=None, note=None)       # at once: a second click must not start another
    threading.Thread(target=comma.check if what == "check" else comma.run, args=() if what == "check" else (count,), daemon=True).start()
  return web.json_response(comma.state)


def drive_data(route):
  segments = available().get(route)
  if not segments:
    raise web.HTTPNotFound()
  d = Drive(route, segments)
  if not d.ok:
    raise web.HTTPNotFound()
  videos = local_videos()
  t0 = float(d.t[0])
  keep = np.arange(0, len(d.t), STEP)
  signals = {}
  for k in GRAPH:
    x = d[k][keep]
    if k in ("brake", "gas", "pressed", "lb", "rb"):          # a short press must not fall between two samples
      n = len(d.t) // STEP * STEP
      peak = d[k][:n].reshape(-1, STEP).max(1)
      x = np.r_[peak, x[len(peak):]]
    signals[k] = np.round(x.astype(float), 5 if k in ("dc", "c") else 2).tolist()
  gps = d.gps[::5]
  return {
    "route": route, "label": d.label(), "t0": t0, "start": d.start, "git": d.git[:9], "params": d.params, "cut": d.errors,
    "t": np.round(d.t[keep] - t0, 2).tolist(), "signals": signals,
    "texts": [[round(x[0] - t0, 2), x[1], x[2]] for x in d.texts],
    "gps": [[round(a - t0, 1), round(b, 6), round(c, 6)] for a, b, c in gps.tolist()],
    "segments": [{"n": n, "t0": round(a - t0, 2), "t1": round(b - t0, 2), "video": f"{route}--{n}" in videos} for n, a, b in d.segments],
  }


async def drive(request):
  route = checked(ROUTE_RE, request.match_info["route"])
  return packed(await asyncio.to_thread(drive_data, route))


def frames_data(seg):
  """int32 header [frames, lines, points] | float64 time of each frame | int16 lead x, y, size | uint8 probabilities | int16 pixels"""
  path = ingest.seg_path(seg)
  if not os.path.exists(path):
    raise web.HTTPNotFound()
  with np.load(path) as z:
    if "empty" in z:
      raise web.HTTPNotFound()
    f = {k: z[k] for k in ("t", "m", "frame_t", "geom", "probs", "lane_x", "video_model", "video_t")} | {"meta": json.loads(str(z["meta"]))}
  lines, prob, lead = overlay(f)
  t = f["video_t"]
  bad = np.isnan(t)
  if bad.any() and not bad.all():
    t = np.interp(np.arange(len(t)), np.flatnonzero(~bad), t[~bad])
  head = np.array([lines.shape[0], lines.shape[1], lines.shape[2], 0], np.int32).tobytes()
  return head + t.astype(np.float64).tobytes() + lead.tobytes() + prob.astype(np.uint8).tobytes() + lines.tobytes()


async def frames(request):
  seg = checked(SEGMENT_RE, request.match_info["seg"])
  return packed(await asyncio.to_thread(frames_data, seg), "application/octet-stream")


async def video(request):
  seg = checked(SEGMENT_RE, request.match_info["seg"])
  got = await asyncio.to_thread(ingest.mp4, seg)
  if got is None:
    raise web.HTTPNotFound()
  return web.FileResponse(got[0], headers={"Content-Type": "video/mp4", "Cache-Control": "no-cache"})


async def video_times(request):
  seg = checked(SEGMENT_RE, request.match_info["seg"])
  got = await asyncio.to_thread(ingest.mp4, seg)
  if got is None:
    raise web.HTTPNotFound()
  return packed(got[1])


# *** problems and the AI fix ***

def listed():
  """The problem list with the case of every moment."""
  return [p for p in sorted_out() if p["moments"] or p["aside"] or p["fixed"]]


def sorted_out():
  drives_ = [{"route": r["route"], "git": r.get("git"), "km": r["km"]} for r in work.results]
  return cases.sort(problems.collect(work.results, work.atc, every=True), jobs.opinions(), cases.put_back(), drives_, driven=limits.read())


async def problem_list(_):
  found, ai = await asyncio.gather(asyncio.to_thread(listed), asyncio.to_thread(fix.ai_state))
  return packed({"version": work.version, "problems": found, "ai": ai, "limits": watch.state,
                 "reasons": [{"id": k, "name": name, "what": what, "todo": todo} for k, (name, what, todo) in causes.WHY.items()]})


async def problem_back(request):
  """The owner puts a moment back among the problems, or takes that back."""
  body = await request.json()
  key, on = body.get("key"), body.get("on")
  if not isinstance(on, bool) or key not in {m["key"] for p in await asyncio.to_thread(listed) for m in p["moments"] + p["aside"]}:
    raise web.HTTPBadRequest()
  cases.set_back(key, on)
  return web.json_response({"ok": True})


async def chosen(request):
  """The moments the window sent, looked up here: nothing of the text for the AI comes from the page but the owner's note."""
  body = await request.json()
  keys, note = body.get("moments"), body.get("note") or ""
  if not isinstance(keys, list) or not isinstance(note, str):
    raise web.HTTPBadRequest()
  known = {m["key"]: {**m, "kind": p["id"], "title": p["title"]} for p in await asyncio.to_thread(listed) for m in p["moments"]}
  found = [known[k] for k in keys if isinstance(k, str) and k in known]
  if not found:
    raise web.HTTPBadRequest()
  return found, note.strip()[:2000]


class Again:
  """The chosen scenes with the code of the working folder: is the problem still there?"""
  def __init__(self):
    self.state = {"busy": False, "done": 0, "total": 0, "error": None, "rows": [], "keys": []}
    self.lock = threading.Lock()

  def start(self, moments):
    with self.lock:
      if self.state["busy"]:
        raise fix.FixError("이미 다시 돌리는 중입니다. 끝난 뒤 눌러 주세요.")
      self.state = {"busy": True, "done": 0, "total": len(moments), "error": None, "rows": [], "keys": [m["key"] for m in moments]}
    threading.Thread(target=self.run, args=(moments,), daemon=True).start()

  def run(self, moments):
    try:
      rows = {r["key"]: r for r in self.turns([m for m in moments if m["kind"] not in rerun.KINDS])}
      scenes = [m for m in moments if m["kind"] in rerun.KINDS]
      if scenes:
        rows |= {r["key"]: r for r in rerun.with_code(scenes, progress=lambda i, n: self.state.update(done=i, total=n))}
      self.state["rows"] = [rows[m["key"]] for m in moments if m["key"] in rows]
    except Exception as e:
      self.state["error"] = str(e) if isinstance(e, rerun.Unavailable) else repr(e)[:300]
    finally:
      self.state["busy"] = False

  def turns(self, moments):
    """The navigation turns: all of them are judged again by the working folder (judge.py), then the list tells which are left."""
    if not moments:
      return []
    work.start()
    while work.again or work.state["busy"]:
      time.sleep(.3)
    left = {m["key"]: m["text"] for p in listed() for m in p["moments"]}
    rest = {"was": None, "now": None, "new": [], "file": None}
    def one(m):
      if m["kind"] not in problems.KINDS or not problems.KINDS[m["kind"]][2]:
        return {**rest, "state": "driver", "text": "다시 돌려서 확인할 수 없는 문제입니다"}
      if m["key"] in left:
        return {**rest, "state": "still", "text": left[m["key"]]}
      return {**rest, "state": "fixed", "text": f"{m['text']} → 없어짐"}
    return [{"key": m["key"], "moment": m, **one(m)} for m in moments]


again = Again()


def list_changed():
  work.version += 1


watch = limits.Limits(lambda: limits.watched(sorted_out()), lambda: work.state["busy"] or again.state["busy"] or jobs.running() is not None, list_changed)


async def again_state(_):
  return packed({**again.state, "names": rerun.STATES, "kinds": [k for k, v in problems.KINDS.items() if v[2] or k in rerun.KINDS]})


async def again_start(request):
  """{"moments": [keys]}: also those set apart, to see whether a fix holds."""
  keys = (await request.json()).get("moments")
  if not isinstance(keys, list):
    raise web.HTTPBadRequest()
  known = {m["key"]: {**m, "kind": p["id"], "title": p["title"]} for p in await asyncio.to_thread(listed) for m in p["moments"] + p["aside"]}
  found = [known[k] for k in dict.fromkeys(k for k in keys if isinstance(k, str)) if k in known]
  if not found:
    raise web.HTTPBadRequest()
  if len(found) > rerun.MAX_SCENES:
    return refused(f"한 번에 {rerun.MAX_SCENES}개까지 다시 돌릴 수 있습니다. 지금 {len(found)}개를 골랐습니다.")
  if work.state["busy"]:
    return refused("새 로그를 읽는 중입니다. 끝난 뒤 다시 눌러 주세요.")
  try:
    again.start(found)
  except fix.FixError as e:
    return refused(e)
  return web.json_response({"ok": True})


async def again_lines(request):
  """The motion of one scene with one code, for the graphs."""
  got = await asyncio.to_thread(rerun.read, checked(rerun.FILE_RE, request.match_info["file"]))
  if not got or "series" not in got:
    raise web.HTTPNotFound()
  return packed(got["series"])


def refused(e):
  return web.json_response({"error": str(e)}, status=409)


async def fix_brief(request):
  moments, note = await chosen(request)
  return web.json_response({"text": await asyncio.to_thread(fix.brief, moments, note, carcode.code_id(carcode.NOW))})


async def fix_start(request):
  moments, note = await chosen(request)
  if work.state["busy"]:
    return refused("새 로그를 읽는 중입니다. 끝난 뒤 다시 눌러 주세요.")
  try:
    job = await asyncio.to_thread(jobs.start, moments, note, (await request.json()).get("auto") is True)
  except fix.FixError as e:
    return refused(e)
  return web.json_response({"id": job.id})


async def fix_list(_):
  return packed(jobs.list())


def fix_job(request):
  job = jobs.jobs.get(checked(fix.JOB_RE, request.match_info["job"]))
  if job is None:
    raise web.HTTPNotFound()
  return job


async def fix_one(request):
  job = fix_job(request)
  return packed({**job.data, "steps": fix.STEPS[job.data["step"]]})


async def fix_do(request):
  job, what = fix_job(request), request.match_info["what"]
  try:
    await asyncio.to_thread(getattr(job, what))
  except fix.FixError as e:
    return refused(e)
  jobs.wake.set()
  if what in ("apply", "undo", "to_car", "take_out"):
    work.start()                          # the working folder changed: its verdicts are made again
  return web.json_response({"ok": True})


# *** why did this scene feel wrong? ***

async def scene(q):
  """The moment at (kind, route, t), whether it is an open problem, and the other navigation problems of its drive."""
  try:
    kind, route, t = str(q["kind"]), checked(ROUTE_RE, str(q["route"])), float(q["t"])
  except (KeyError, ValueError):
    raise web.HTTPBadRequest() from None
  found, others = None, []
  for p in await asyncio.to_thread(listed):
    for m in p["moments"] + p["aside"]:
      if m["route"] == route and p["id"] == kind and abs(m["t"] - t) < .06:
        found = {**m, "kind": kind, "title": p["title"]}, m in p["moments"]
      elif m["route"] == route and problems.KINDS[p["id"]][2]:
        others.append({**m, "kind": p["id"], "cause": None})
  if found is None:
    raise web.HTTPNotFound()
  return *found, others


async def why_look(request):
  """?kind=mark&route=...&t=...: what the log shows of the scene, and what the AI said of it before."""
  m, is_open, others = await scene(request.query)
  return packed({"key": m["key"], "open": is_open, "ask": asking.read(m["key"]), **await asyncio.to_thread(why.look, m, others)})


async def why_state(request):
  return packed(asking.read(request.query.get("key", "")))


async def why_ask(request):
  """{"kind", "route", "t", "note": what felt wrong}"""
  body = await request.json()
  m, _, others = await scene(body)
  note = body.get("note") or ""
  if not isinstance(note, str):
    raise web.HTTPBadRequest()
  try:
    await asyncio.to_thread(asking.start, m, note.strip()[:1000], others)
  except fix.FixError as e:
    return refused(e)
  return packed(asking.read(m["key"]))


async def why_stop(_):
  await asyncio.to_thread(asking.stop)
  return web.json_response({"ok": True})


# *** the AI about a whole drive ***

def drive_facts(route):
  """(the indicators of the drive, the problem list they come from)"""
  r = next((r for r in work.results if r["route"] == route), None)
  segments = available().get(route)
  if r is None or not segments:
    raise web.HTTPNotFound()
  found = listed()
  hands = rating._job((route, segments, r.get("events") or []))[1]
  return analysis.facts(r, work.results, found, work.ratings.get(route), hands), found


def analysis_data(route):
  facts, found = drive_facts(route)
  now, answers = analysing.read(route), analysing.all(route)
  return {"facts": facts, "scenes": analysis.told_before(facts, asking), "now": now if now and now["step"] != "done" else None, "error": now and now.get("error"),
          "answers": [analysis.shown(a, found) | {"older": analysis.older(a, facts), "log": []} for a in answers]}


async def analysis_one(request):
  """The indicators of a drive, the AI's answers about it (the newest first) and about its scenes, and the question that is running."""
  return packed(await asyncio.to_thread(analysis_data, checked(ROUTE_RE, request.match_info["route"])))


async def analysis_state(request):
  return packed(analysing.read(checked(ROUTE_RE, request.match_info["route"])))


async def analysis_ask(request):
  """{"note": what the owner asks or adds}"""
  route, note = checked(ROUTE_RE, request.match_info["route"]), (await request.json()).get("note") or ""
  if not isinstance(note, str):
    raise web.HTTPBadRequest()
  if work.state["busy"]:
    return refused("새 로그를 읽는 중입니다. 끝난 뒤 다시 눌러 주세요.")
  facts, _ = await asyncio.to_thread(drive_facts, route)
  try:
    await asyncio.to_thread(analysing.start, {"key": route, "facts": facts, "before": analysis.told_before(facts, asking)}, note.strip()[:1000], None)
  except fix.FixError as e:
    return refused(e)
  return packed(analysing.read(route))


async def analysis_stop(_):
  await asyncio.to_thread(analysing.stop)
  return web.json_response({"ok": True})


async def refresh(_):
  work.start()
  return web.json_response({"ok": True})


# the owner's own score per drive: used to check the weights
OWN = os.path.join(CACHE, "my_scores.json")


def own_scores():
  try:
    with open(OWN, encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


async def get_own(_):
  return web.json_response(own_scores())


async def set_own(request):
  route = checked(ROUTE_RE, request.match_info["route"])
  value = (await request.json()).get("score")
  if value is not None and not (isinstance(value, int) and 0 <= value <= 100):
    raise web.HTTPBadRequest()
  data = own_scores()
  if value is None:
    data.pop(route, None)
  else:
    data[route] = value
  with open(OWN + ".tmp", "w", encoding="utf8") as f:
    json.dump(data, f)
  os.replace(OWN + ".tmp", OWN)
  return web.json_response(data)


async def index(_):
  return web.FileResponse(os.path.join(HERE, "web", "index.html"), headers={"Cache-Control": "no-cache"})


@web.middleware
async def local_only(request, handler):
  """Another web page open in a browser on this PC must not reach the logs (DNS rebinding, cross-site posts)."""
  if not re.fullmatch(r"(127\.0\.0\.1|localhost)(:\d+)?", request.host):
    raise web.HTTPForbidden()
  origin = request.headers.get("Origin")
  if request.method != "GET" and origin is not None and origin.split("//")[-1] != request.host:
    raise web.HTTPForbidden()
  response = await handler(request)
  if request.path.startswith("/web/"):
    response.headers["Cache-Control"] = "no-cache"
  return response


def application():
  app = web.Application(middlewares=[local_only])
  app.add_routes([
    web.get("/", index), web.static("/web", os.path.join(HERE, "web")),
    web.get("/api/drives", drives), web.get("/api/state", state), web.post("/api/refresh", refresh),
    web.post("/api/sync/{what:check|start|stop}", sync_do),
    web.get("/api/drive/{route}", drive), web.get("/api/frames/{seg}", frames),
    web.get("/api/video/{seg}.mp4", video), web.get("/api/times/{seg}", video_times),
    web.get("/api/trip/{route}", trip_one), web.get("/api/history", trip_history), web.get("/api/health", car_health), web.post("/api/health/seen", car_seen), web.get("/api/dpf", dpf_list), web.get("/api/memory", memory), web.get("/api/brakes/{route}", brakes), web.post("/api/memory/read", memory_read), web.get("/api/atc", atc_all), web.get("/api/atc/{route}", atc),
    web.get(r"/api/map/{level:[01]}/{x:\d+}/{y:\d+}", map_tile), web.get("/api/places/{route}", places),
    web.get("/api/problems", problem_list), web.post("/api/problems/back", problem_back), web.post("/api/brief", fix_brief), web.get("/api/fix", fix_list), web.post("/api/fix", fix_start),
    web.get("/api/fix/{job}", fix_one), web.post("/api/fix/{job}/{what:stop|apply|undo|discard|to_car|take_out}", fix_do),
    web.get("/api/again", again_state), web.post("/api/again", again_start), web.get("/api/again/{file}", again_lines),
    web.get("/api/why", why_look), web.get("/api/why/ask", why_state), web.post("/api/why/ask", why_ask), web.post("/api/why/stop", why_stop),
    web.post("/api/analysis/stop", analysis_stop), web.get("/api/analysis/{route}", analysis_one), web.post("/api/analysis/{route}", analysis_ask), web.get("/api/analysis/{route}/now", analysis_state),
    web.get("/api/own", get_own), web.post("/api/own/{route}", set_own),
  ])
  return app


def open_window(url):
  for base in (os.getenv("ProgramFiles(x86)"), os.getenv("ProgramFiles")):
    edge = os.path.join(base or "", "Microsoft/Edge/Application/msedge.exe")
    if os.path.exists(edge):
      # a profile of its own makes it a separate program: it ends when the window is closed
      return subprocess.Popen([edge, f"--app={url}", "--window-size=1500,950", "--no-first-run",
                               f"--user-data-dir={os.path.join(CACHE, 'window')}"])
  import webbrowser
  webbrowser.open(url)
  return None


def not_said(loop, context):
  """The window drops a video it does not need any more. asyncio on Windows then closes a connection that is gone already and tells of it with
  a traceback (proactor_events._call_connection_lost). Nothing is wrong: only this one is left out."""
  if isinstance(context.get("exception"), ConnectionResetError) and "_call_connection_lost" in repr(context.get("handle")):
    return
  loop.default_exception_handler(context)


async def serve(args):
  asyncio.get_running_loop().set_exception_handler(not_said)
  runner = web.AppRunner(application())
  await runner.setup()
  site = web.TCPSite(runner, "127.0.0.1", args.port)
  await site.start()
  url = f"http://127.0.0.1:{site._server.sockets[0].getsockname()[1]}"
  print(f"Equinox 재생기: {url}  (끝내기: 창을 닫거나 Ctrl+C)", flush=True)
  watch.start()
  work.start()
  threading.Thread(target=look_out, daemon=True).start()
  window = None if args.no_window else open_window(url)
  began = time.monotonic()
  while True:
    await asyncio.sleep(1)
    if window is not None and window.poll() is not None:
      if time.monotonic() - began > 5:
        return
      window = None                       # the window was handed to a running Edge: keep serving


def main():
  p = argparse.ArgumentParser()
  p.add_argument("--port", type=int, default=0)
  p.add_argument("--no-window", action="store_true")
  args = p.parse_args()
  os.makedirs(CACHE, exist_ok=True)
  if not os.path.exists(score.BASELINE):
    sys.exit("baseline.npz is missing: run  python score.py --baseline")
  jobs.load()
  jobs.changed = work.start
  jobs.watch()
  try:
    asyncio.run(serve(args))
  except KeyboardInterrupt:
    pass
  finally:
    comma.stop()
    jobs.close()
    asking.stop()
    analysing.stop()


if __name__ == "__main__":
  freeze_support()
  main()
