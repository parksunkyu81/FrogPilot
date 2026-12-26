#!/usr/bin/env python3
"""Everything the ATC code reads, and what it answered in the car, from the RLOGs of the drives with navigation.

  python atc_inputs.py [start of a route name]
"""
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

import ingest
from config import CACHE, local_rlogs
from drive import COL, available

VERSION = 3
DIR = os.path.join(CACHE, f"atc_v{VERSION}")

CAR = ["v", "a", "wheel", "torque", "pressed", "lb", "rb", "lbs", "rbs", "v_cluster"]
NAV = ["info", "dist", "cap", "target", "target_dist", "target_info", "age", "active", "highway", "cam_type", "cam_dist", "cam_limit",
       "section_limit", "section_dist", "bump_dist"]
STATE = ["lat", "long", "active", "lateral_check", "aol_allowed", "aol_enabled", "pitch"]
MODEL = ["lc_state", "lc_dir", "desire", "latch", "heading", "hold", "pending", "by_driver"]      # the car's answers, but for desireState
PLAN = ["prompt", "kind", "atc_cap", "slowdown", "voice", "voice_kph", "cap", "source"]


def path(seg):
  return os.path.join(DIR, seg + ".npz")


def read(file):
  import zstandard
  log = ingest.schema()
  with open(file, "rb") as f:
    raw = zstandard.ZstdDecompressor().stream_reader(f).read()
  car, nav, model, plan = ([], []), ([], []), ([], []), ([], [])
  atc_type, geometry, probs, end, nav_state, model_state, plan_state = [], [], [], [], [], [], []
  state = dict.fromkeys(STATE, 0.)
  meta = {"params": {}, "git": "", "alt": 0}
  known = set()
  events = []
  try:
    for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
      try:
        events.append((e.logMonoTime, e.which(), e))
      except Exception:       # a message this schema does not know
        continue
  except Exception as x:      # the last segment of a drive can be cut off
    meta["error"] = repr(x)[:160]
  events.sort(key=lambda q: q[0])       # the log holds each process's messages in order, but not one process's against another's
  for t, w, e in events:
    t *= 1e-9
    if w == "carState":
      c = e.carState
      car[0].append(t)
      car[1].append((c.vEgo, c.aEgo, c.steeringAngleDeg, c.steeringTorque, c.steeringPressed, c.leftBlinker, c.rightBlinker,
                     c.leftBlindspot, c.rightBlindspot, c.vEgoCluster))
    elif w == "carControl":
      state["lat"], state["long"] = e.carControl.latActive, e.carControl.longActive
      if len(e.carControl.orientationNED) == 3:
        state["pitch"] = e.carControl.orientationNED[1]        # > 0: uphill
      known.add(w)
    elif w == "selfdriveState":
      state["active"] = e.selfdriveState.active
      known.add(w)
    elif w == "frogpilotCarState":
      state["aol_allowed"], state["aol_enabled"] = e.frogpilotCarState.alwaysOnLateralAllowed, e.frogpilotCarState.alwaysOnLateralEnabled
      known.add(w)
    elif w == "equinoxNavi":
      q = e.equinoxNavi
      nav[0].append(t)
      nav[1].append((q.xTurnInfo, q.xDistToTurn, q.atcDesiredSpeed, q.atcTargetSpeed, q.atcTargetDist, q.atcTargetTurnInfo, q.lastPacketAgeS, q.active,
                     q.isHighway, q.camType, q.camLimitSpeedLeftDist, q.camLimitSpeed, q.sectionLimitSpeed, q.sectionLeftDist, q.bumpLeftDist))
      atc_type.append(str(q.atcType))
    elif w == "modelV2":
      m = e.modelV2
      if len(m.position.x) != 33 or len(m.laneLines) != 4 or len(m.meta.desireState) < 5:
        continue
      model[0].append(t)
      model[1].append([m.meta.laneChangeState.raw, m.meta.laneChangeDirection.raw, *([np.nan] * 6)])
      geometry.append(np.concatenate([np.array(x, np.float32) for x in (*(q.y for q in m.laneLines), *(q.y for q in m.roadEdges), m.position.x, m.position.y)]))
      probs.append([*m.laneLineProbs, *list(m.meta.desireState)[:8]])
      model_state.append([*state.values(), len(known) == 4])
      end.append("")
    elif w == "frogpilotModelV2" and model[1]:
      q = e.frogpilotModelV2
      model[1][-1][2:] = [q.equinoxDesire, q.equinoxTurnLatched, q.equinoxTurnHeadingDeg, q.equinoxLaneChangeHoldReason,
                          q.equinoxAutoLaneChangePending, q.equinoxTurnByDriver]
      end[-1] = str(q.equinoxTurnEndReason)
    elif w == "frogpilotPlan":
      q = e.frogpilotPlan
      state["lateral_check"] = q.lateralCheck
      known.add(w)
      plan[0].append(t)
      plan[1].append((q.equinoxAtcPrompt, q.equinoxAtcPromptKind, q.equinoxAtcCapKph, q.equinoxAtcTurnSlowdownKph, q.equinoxAtcVoiceInfo,
                      q.equinoxAtcVoiceKph, q.equinoxSpeedCapKph, q.equinoxSpeedSource))
      plan_state.append(state["long"])
    elif w == "carParams":
      meta["alt"] = int(e.carParams.alternativeExperience)
    elif w == "initData":
      meta["git"] = str(e.initData.gitCommit)
      for p in e.initData.params.entries:
        if p.key.startswith("Equinox") or p.key in ("LaneChanges", "NudgelessLaneChange", "LaneDetectionWidth"):
          meta["params"][p.key] = bytes(p.value).decode("utf8", "replace")
  if not car[0] or not model[0]:
    return dict(empty=True)

  def table(x, n):
    return np.array(x, np.float32).reshape(-1, n)
  return dict(car_t=np.array(car[0]), car=table(car[1], len(CAR)), nav_t=np.array(nav[0]), nav=table(nav[1], len(NAV)),
              model_t=np.array(model[0]), model=table(model[1], len(MODEL)), geometry=np.array(geometry), probs=table(probs, 12),
              state=table(model_state, len(STATE) + 1), plan_t=np.array(plan[0]), plan=table(plan[1], len(PLAN)), plan_long=np.array(plan_state, bool),
              text=json.dumps({"atc": atc_type, "end": end, "meta": meta}, ensure_ascii=False))


def job(item):
  seg, file = item
  try:
    data = read(file)
    tmp = f"{path(seg)}.{os.getpid()}.npz"
    np.savez(tmp, **data)
    os.replace(tmp, path(seg))
    return seg, None
  except Exception as x:
    return seg, repr(x)[:200]


def navigated(route, segments):
  """The drive had a navigation instruction at some time (the ATC code had something to do)."""
  for n in segments:
    with np.load(ingest.seg_path(f"{route}--{n}")) as z:
      if "empty" not in z and (z["m"][:, COL["info"]] > 0).any():
        return True
  return False


def todo(prefix=""):
  os.makedirs(DIR, exist_ok=True)
  logs, out = local_rlogs(), []
  for route, segments in sorted(available().items(), reverse=True):
    want = [n for n in segments if not os.path.exists(path(f"{route}--{n}"))]
    if route.startswith(prefix) and want and navigated(route, segments):
      out += [(f"{route}--{n}", logs[f"{route}--{n}"]) for n in want if f"{route}--{n}" in logs]
  return out


class Inputs:
  """One drive, all segments put together."""
  def __init__(self, route, segments):
    parts, self.atc_type, self.end, self.params, self.git, self.alt = [], [], [], {}, "", 0
    for n in segments:
      if not os.path.exists(path(f"{route}--{n}")):
        continue
      with np.load(path(f"{route}--{n}")) as z:
        if "empty" in z:
          continue
        parts.append({k: z[k] for k in z.files if k != "text"})
        text = json.loads(str(z["text"]))
      self.atc_type += text["atc"]
      self.end += text["end"]
      self.params = self.params or text["meta"]["params"]       # as they were when the drive began
      self.git = self.git or text["meta"]["git"]
      self.alt = text["meta"]["alt"] or self.alt
    self.ok = bool(parts)
    if self.ok:
      for k in parts[0]:
        setattr(self, k, np.concatenate([p[k] for p in parts]))

  def param(self, name, default):
    try:
      return int(float(self.params[name]))
    except (KeyError, ValueError):
      return default


def main():
  jobs = todo(sys.argv[1] if len(sys.argv) > 1 else "")
  start = time.monotonic()
  print(len(jobs), "segments to read", flush=True)
  with Pool(5, initializer=ingest.low_priority) as pool:
    for i, (seg, err) in enumerate(pool.imap_unordered(job, jobs), 1):
      if err:
        print(seg, err, flush=True)
      if i % 100 == 0:
        print(f"{i}/{len(jobs)}  {time.monotonic() - start:.0f} s", flush=True)
  print(f"done in {time.monotonic() - start:.0f} s")


if __name__ == "__main__":
  main()
