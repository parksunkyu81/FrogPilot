#!/usr/bin/env python3
"""One RLOG segment -> what the screen and the score need, kept in the replay cache.

  python ingest.py              every segment not in the cache yet, newest first
  python ingest.py 0000004c     only the routes whose name starts like this
"""
import json
import os
import re
import shutil
import sys
import threading
import time
from multiprocessing import Pool

import numpy as np

from config import CACHE, REPO, local_rlogs, local_videos

VERSION = 3       # raise it when the cache contents change: older files are read again
DT = 0.02         # the signals are kept at 50 Hz
SEG_DIR = os.path.join(CACHE, f"seg_v{VERSION}")
MP4_DIR = os.path.join(CACHE, "video")

SIGNALS = {
  "carState": ["v", "a", "wheel", "driver_tq", "pressed", "fault", "lb", "rb", "brake", "gas", "v_set"],
  "carControl": ["lat", "long", "tq", "accel_cmd"],
  "controlsState": ["dc", "c"],
  "modelV2": ["lc_state", "lp1", "lp2", "ly1", "ly2"],
  "frogpilotModelV2": ["desire", "latch"],
  "equinoxNavi": ["info", "dist", "atc_cap", "atc_target"],
  "radarState": ["lead", "lead_d", "lead_v", "lead_y"],
  "frogpilotPlan": ["cap", "prompt"],
}
COLUMNS = [c for cols in SIGNALS.values() for c in cols]
TEXTS = ("alert", "atc", "end", "road", "tbt")
MIN_CAMERA = {"ar0231": (2648., 1928, 1208), "ox03c10": (2648., 1928, 1208), "os04c10": (1141.5, 1344, 760)}

_log = None


def schemas():
  """The log, car and custom message definitions.
  cereal/car.capnp is a git symlink, which Windows checks out as a text file holding the path: loading log.capnp in place
  aborts Python. So the schema is put together in the cache with the real file."""
  global _log
  if _log is None:
    import capnp
    capnp.remove_import_hook()
    src = os.path.join(REPO, "cereal")
    out = os.path.join(CACHE, "schema", str(os.getpid()))
    os.makedirs(os.path.join(out, "include"), exist_ok=True)
    for name in ("log.capnp", "custom.capnp", "legacy.capnp", "include/c++.capnp"):
      shutil.copyfile(os.path.join(src, name), os.path.join(out, name))
    shutil.copyfile(os.path.join(REPO, "opendbc_repo/opendbc/car/car.capnp"), os.path.join(out, "car.capnp"))
    _log = {name: capnp.load(os.path.join(out, name + ".capnp")) for name in ("log", "car", "custom")}
    shutil.rmtree(out, ignore_errors=True)
  return _log


def schema():
  return schemas()["log"]


def seg_path(seg):
  return os.path.join(SEG_DIR, seg + ".npz")


def _cm(values):
  return np.clip(np.nan_to_num(np.asarray(values, np.float32)) * 100., -32767, 32767).astype(np.int16)


def read_segment(path):
  import zstandard
  log = schema()
  with open(path, "rb") as f:
    raw = zstandard.ZstdDecompressor().stream_reader(f).read()

  rows = {k: ([], []) for k in SIGNALS}
  texts, last = [], {}
  meta = {"params": {}, "git": "", "error": None}
  frame_t, frame_id, geom, probs, gps, enc = [], [], [], [], [], {}
  lane_x = None
  wall = None

  def text(t, kind, value):
    if last.get(kind, "") != value:
      last[kind] = value
      texts.append([t, kind, value])

  try:
    for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
      try:
        w = e.which()
      except Exception:   # a message this schema does not know
        continue
      t = e.logMonoTime * 1e-9
      r = None
      if w == "carState":
        c = e.carState
        r = (c.vEgo, c.aEgo, c.steeringAngleDeg, c.steeringTorque, c.steeringPressed, c.steerFaultTemporary or c.steerFaultPermanent,
             c.leftBlinker, c.rightBlinker, c.brakePressed, c.gasPressed, c.vCruiseCluster)
      elif w == "carControl":
        c = e.carControl
        r = (c.latActive, c.longActive, c.actuators.torque, c.actuators.accel)
      elif w == "controlsState":
        r = (e.controlsState.desiredCurvature, e.controlsState.curvature)
      elif w == "modelV2":
        m = e.modelV2
        if len(m.position.x) != 33 or len(m.laneLines) != 4:
          continue
        r = (m.meta.laneChangeState.raw, m.laneLineProbs[1], m.laneLineProbs[2], m.laneLines[1].y[0], m.laneLines[2].y[0])
        frame_t.append(t)
        frame_id.append(m.frameId)
        if lane_x is None:
          lane_x = np.array(m.laneLines[0].x, np.float32)
        g = [m.position.x, m.position.y, m.position.z]
        for line in (*m.laneLines, *m.roadEdges):
          g += [line.y, line.z]
        geom.append(np.concatenate([_cm(list(x)) for x in g]))
        probs.append([*m.laneLineProbs, *(max(0., 1. - s) for s in m.roadEdgeStds)])
      elif w == "frogpilotModelV2":
        q = e.frogpilotModelV2
        r = (q.equinoxDesire, q.equinoxTurnLatched)
        text(t, "end", str(q.equinoxTurnEndReason))
      elif w == "equinoxNavi":
        q = e.equinoxNavi
        r = (q.xTurnInfo, q.xDistToTurn, q.atcDesiredSpeed, q.atcTargetSpeed)
        text(t, "atc", str(q.atcType))
        text(t, "road", str(q.posRoadName))
        text(t, "tbt", str(q.tbtMainText))
      elif w == "radarState":
        q = e.radarState.leadOne
        r = (q.status, q.dRel, q.vLead, q.yRel)
      elif w == "frogpilotPlan":
        r = (e.frogpilotPlan.equinoxSpeedCapKph, e.frogpilotPlan.equinoxAtcPrompt)
      elif w == "selfdriveState":
        q = e.selfdriveState
        last["alert_op"] = " · ".join(x for x in (str(q.alertText1), str(q.alertText2)) if x)
        text(t, "alert", last["alert_op"] or last.get("alert_fp", ""))
      elif w == "frogpilotSelfdriveState":
        q = e.frogpilotSelfdriveState
        last["alert_fp"] = " · ".join(x for x in (str(q.alertText1), str(q.alertText2)) if x)
      elif w == "bookmarkButton":        # the RPM tile or the sidebar's flag. In the cache since 2026-12-30, older files are not read again for it
        texts.append([t, "mark", "1"])
      elif w == "gpsLocationExternal":
        q = e.gpsLocationExternal
        if q.hasFix:
          gps.append((t, q.latitude, q.longitude))
          if q.unixTimestampMillis > 1.6e12:
            wall = q.unixTimestampMillis * 1e-3 - t
      elif w == "clocks":
        if wall is None and e.clocks.wallTimeNanos > 1.6e18:
          wall = e.clocks.wallTimeNanos * 1e-9 - t
      elif w == "qRoadEncodeIdx":
        q = e.qRoadEncodeIdx
        enc[q.segmentId] = (q.frameId, q.timestampEof * 1e-9)
      elif w == "liveCalibration":
        q = e.liveCalibration
        if len(q.rpyCalib) == 3:
          meta["rpy"] = [float(x) for x in q.rpyCalib]
        if len(q.height):
          meta["height"] = float(q.height[0])
      elif w == "roadCameraState":
        meta.setdefault("camera", str(e.roadCameraState.sensor))
      elif w == "initData":
        meta["git"] = str(e.initData.gitCommit)
        for p in e.initData.params.entries:
          if p.key.startswith("Equinox") and len(p.value) < 40:
            meta["params"][p.key] = bytes(p.value).decode("utf8", "replace")
      if r is not None:
        rows[w][0].append(t)
        rows[w][1].append([float(x) for x in r])
  except Exception as x:    # the last segment of a drive can be cut off: keep what was read
    meta["error"] = repr(x)[:160]

  ts = rows["carState"][0]
  if len(ts) < 100 or not frame_t:
    return None
  t = np.arange(ts[0], ts[-1], DT)
  cols = []
  for k, names in SIGNALS.items():
    st, sv = rows[k]
    if st:
      i = np.searchsorted(st, t, side="right") - 1
      x = np.asarray(sv, np.float32)[np.clip(i, 0, None)]
      x[i < 0] = 0.
    else:
      x = np.zeros((len(t), len(names)), np.float32)
    cols.append(x)

  # video frame i -> the model output made from that very frame, and when it was taken
  index = {f: i for i, f in enumerate(frame_id)}
  n = max(enc) + 1 if enc else 0
  video_model = np.array([index.get(enc[i][0], -1) if i in enc else -1 for i in range(n)], np.int32)
  video_t = np.array([enc[i][1] if i in enc else np.nan for i in range(n)])
  meta["wall"] = wall
  meta["intrinsics"] = MIN_CAMERA.get(meta.get("camera", ""), MIN_CAMERA["ar0231"])
  return dict(t=t, m=np.hstack(cols), frame_t=np.array(frame_t), geom=np.array(geom), probs=(np.clip(probs, 0, 1) * 255).astype(np.uint8),
              lane_x=lane_x, gps=np.array(gps).reshape(-1, 3), video_model=video_model, video_t=video_t,
              meta=json.dumps(meta), texts=json.dumps(texts, ensure_ascii=False))


def ingest(job):
  seg, path = job
  out = seg_path(seg)
  try:
    data = read_segment(path)
    if data is None:
      data = dict(empty=True)
    tmp = f"{out}.{os.getpid()}.npz"
    np.savez(tmp, **data)
    os.replace(tmp, out)
    return seg, None
  except Exception as x:
    return seg, repr(x)[:200]


def todo(prefix=""):
  os.makedirs(SEG_DIR, exist_ok=True)
  logs = local_rlogs()
  order = sorted(logs, key=lambda s: (s.rsplit("--", 1)[0], int(s.rsplit("--", 1)[1])), reverse=True)
  return [(s, logs[s]) for s in order if s.startswith(prefix) and not os.path.exists(seg_path(s))]


_mp4_lock = threading.Lock()


def mp4(seg):
  """qcamera.ts -> mp4 without re-encoding. Returns (path, [seconds of each frame]) or None without a video."""
  out = os.path.join(MP4_DIR, seg + ".mp4")
  idx = out[:-4] + ".json"
  with _mp4_lock:       # the window asks for the video and its times at once
    if not (os.path.exists(out) and os.path.exists(idx)):
      src = local_videos().get(seg)
      times = _remux(src, out) if src else None
      if times is None:
        return None
      with open(idx, "w") as f:
        json.dump(times, f)
  with open(idx) as f:
    return out, json.load(f)


def _remux(src, out):
  import av
  os.makedirs(MP4_DIR, exist_ok=True)
  tmp = f"{out}.{os.getpid()}.mp4"
  try:
    with av.open(src) as i:
      if not i.streams.video:
        return None
      s = i.streams.video[0]
      with av.open(tmp, "w", options={"movflags": "faststart"}) as o:
        dst = o.add_stream_from_template(s)
        first = None
        for p in i.demux(s):
          if p.dts is None:
            continue
          first = p.dts if first is None else first
          p.pts, p.dts = p.pts - first, p.dts - first
          p.stream = dst
          o.mux(p)
    with av.open(tmp) as i:
      s = i.streams.video[0]
      times = sorted(float(p.pts * s.time_base) for p in i.demux(s) if p.pts is not None)
  except av.FFmpegError:        # an empty or cut file: the power went off while it was written
    return None
  os.replace(tmp, out)
  return [round(x, 4) for x in times]


def low_priority():
  if os.name == "nt":
    import ctypes
    ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)  # below normal


def main():
  prefix = sys.argv[1] if len(sys.argv) > 1 else ""
  if prefix and not re.fullmatch(r"[0-9a-f-]+", prefix):
    sys.exit("usage: ingest.py [start of a route name]")
  jobs = todo(prefix)
  start = time.monotonic()
  print(len(jobs), "segments to read", flush=True)
  with Pool(5, initializer=low_priority) as pool:
    for i, (seg, err) in enumerate(pool.imap_unordered(ingest, jobs), 1):
      if err:
        print(seg, err, flush=True)
      if i % 100 == 0:
        print(f"{i}/{len(jobs)}  {time.monotonic() - start:.0f} s", flush=True)
  print(f"done in {time.monotonic() - start:.0f} s")


if __name__ == "__main__":
  main()
