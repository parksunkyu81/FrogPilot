#!/usr/bin/env python3
"""Runs the car's ATC code again on what a drive logged.

  python atc_replay.py [start of a route name] [--now]     how closely the replay follows the car

  equinox_auto_turn_control   stage and speed cap        at every equinoxNavi
  equinox_desire              turn / lane change signal  at every modelV2
  equinox_atc, _speed_limiter prompts, the cap in force  at every equinoxPlan

A drive is always run from its beginning: the code remembers earlier turns.
"""
import inspect
import sys
import time
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import carcode
import ingest
from atc_inputs import CAR, MODEL, NAV, PLAN, STATE, Inputs, path
from drive import available

C, N, S, M, P = ({k: i for i, k in enumerate(x)} for x in (CAR, NAV, STATE, MODEL, PLAN))
TYPES = {1: 12, 2: 13, 3: 7, 4: 6, 5: 131, 6: 153, 7: 14, 8: 201, 0: 51}     # xTurnInfo -> a TmapNda turn type that maps to it
NAVI_TIMEOUT = 0.5
AOL = 32                       # ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
DECEL_CHOICES = (15, 20, 25, 30, 35)
SETTINGS = ("turn_speed", "turn_end", "decel")


# *** inputs the log does not hold, worked back from what it does ***

def instructions(info, dist):
  """[(first, last + 1)]: one navigation instruction each."""
  new = np.r_[True, (np.diff(info) != 0) | (np.diff(dist) > 30.)]
  edge = np.r_[np.flatnonzero(new), len(info)]
  return list(zip(edge[:-1], edge[1:], strict=True))


def road_limits(x):
  """Road limit [km/h] at every equinoxNavi. A fork's target speed is the limit itself; a turn's lane stage starts 160 m, 200 m or
  350 m ahead at 30, 50 or 100 km/h. In between the nearest known one is used."""
  info, dist, target, tinfo = (x.nav[:, N[k]] for k in ("info", "dist", "target", "target_info"))
  limit = np.where(np.isin(tinfo, (3, 4, 6)) & (target >= 20.), target, np.nan)
  for a, b in instructions(info, dist):
    if info[a] in (1, 2):
      far = np.array([s.endswith("prepare") for s in x.atc_type[a:b]])
      k = np.flatnonzero(far[:-1] & ~far[1:])
      if len(k) and dist[a + k[0]] - dist[a + k[0] + 1] < 5.:
        start = (dist[a + k[0]] + dist[a + k[0] + 1]) / 2.
        if 155. <= start <= 355.:
          limit[a + int(k[0])] = round(float(np.interp(start, (160, 200, 350), (30, 50, 100))) / 10.) * 10.
  known = np.flatnonzero(~np.isnan(limit))
  if not len(known):
    return np.full(len(info), 50.)
  every = np.arange(len(info))
  k = np.clip(np.searchsorted(known, every), 1, max(len(known) - 1, 1))
  after, before = known[np.minimum(k, len(known) - 1)], known[k - 1]
  return limit[np.where(np.abs(every - before) <= np.abs(after - every), before, after)]


def turn_end_time(x):
  """[s] before the turn by which the target speed is reached. The setting's default was another one in the first version, so a drive
  without the setting is measured: distance to the point less distance to the target speed."""
  if "EquinoxAtcTurnEnd" in x.params:
    return x.param("EquinoxAtcTurnEnd", 3)
  info, dist, target, d, tinfo = (x.nav[:, N[k]] for k in ("info", "dist", "target", "target_dist", "target_info"))
  ok = (tinfo == info) & (d > 5.) & (target >= 10.)
  return int(np.clip(round(float(np.median((dist[ok] - d[ok]) / (target[ok] / 3.6)))), 0, 30)) if ok.sum() > 20 else 3


def decel_slopes(x, start):
  """Slowdown slope [m/s²] of the "Auto" setting, which the car learns as it drives and reads again once a minute: one value per
  minute, from the caps it asked for. Taking it at every moment instead would make the comparison of the caps meaningless."""
  t, cap, target, d = x.nav_t, x.nav[:, N["cap"]] / 3.6, x.nav[:, N["target"]] / 3.6, x.nav[:, N["target_dist"]]
  if not len(t):
    return np.zeros(0)
  room = d - 2. * target                # calculate_current_speed(): safe_sec = 2
  ok = np.flatnonzero((cap > target + .5) & (cap < 69.) & (target > 0.) & (room > 15.))
  if len(ok) < 5:
    return np.full(len(t), float(start))
  slope = (cap[ok] ** 2 - target[ok] ** 2) / 2. / room[ok]

  def per_minute(phase):
    minute = ((t[ok] - t[0] + phase) // 60.).astype(int)
    return minute, {m: float(np.median(slope[minute == m])) for m in np.unique(minute)}

  def misfit(phase):
    minute, values = per_minute(phase)
    return float(np.abs(slope - np.array([values[m] for m in minute])).sum())
  phase = min(np.arange(0., 60., 1.), key=misfit)            # when in the minute it reads
  values = per_minute(phase)[1]
  known = np.array(sorted(values))
  minute = ((t - t[0] + phase) // 60.).astype(int)
  k = np.clip(np.searchsorted(known, minute, side="right") - 1, 0, None)
  return np.array([values[m] for m in known])[k]


def next_turns(x):
  """The instruction after the current one (type, metres beyond it), where the car slowed for that one already."""
  info, dist, target, d, tinfo = (x.nav[:, N[k]] for k in ("info", "dist", "target", "target_dist", "target_info"))
  end = turn_end_time(x)
  kind, gap = np.full(len(info), -1), np.zeros(len(info))
  for a, b in instructions(info, dist):
    q = (tinfo[a:b] != info[a:b]) & (tinfo[a:b] > 0) & (d[a:b] > 0.) & (dist[a:b] > 0.)
    if q.sum() >= 3:
      values, count = np.unique(tinfo[a:b][q], return_counts=True)
      k = int(values[count.argmax()])
      q &= tinfo[a:b] == k
      far = d[a:b][q] + end * target[a:b][q] / 3.6 - dist[a:b][q]
      if np.median(far) > 5.:
        kind[a:b], gap[a:b] = TYPES.get(k, -1), float(np.median(far))
  return kind, gap


# *** the messages the code reads ***

class _Line:
  __slots__ = ("y",)

  def __init__(self, y):
    self.y = y


class _Sub(dict):
  """What the planner's SubMaster gives: the last message of each kind and when it came."""
  def __init__(self):
    super().__init__()
    self.recv_time = {}


def _car(r):
  return SimpleNamespace(vEgo=float(r[0]), aEgo=float(r[1]), steeringAngleDeg=float(r[2]), steeringTorque=float(r[3]), steeringPressed=bool(r[4]),
                         leftBlinker=bool(r[5]), rightBlinker=bool(r[6]), leftBlindspot=bool(r[7]), rightBlindspot=bool(r[8]), vEgoCluster=float(r[9]),
                         gearShifter="drive")       # the inputs do not hold the gear


def _int(x):
  return int(getattr(x, "raw", x))


def run(x, code, settings=None, memory=None):
  """The answers of `code` (carcode.load) to the drive `x` (Inputs). settings: {turn_speed, turn_end, decel} to try other values.
  memory(model frame, turn latched): equinoxNavi.turnMemoryStart, turnMemoryDist for the next frame (turn_memory.py)."""
  s = settings or {}
  mode = x.param("EquinoxAtc", 2)
  turn_speed = s.get("turn_speed", x.param("EquinoxAtcTurnSpeed", 15))
  turn_end = s.get("turn_end", turn_end_time(x))
  decel = s.get("decel", x.param("EquinoxAtcDecelRate", 10))
  decel = decel if decel in DECEL_CHOICES else 0
  learned = code.turn.auto_decel_rate(x.params.get("EquinoxCoastLearn"))
  slopes = decel_slopes(x, learned) if x.param("EquinoxAtcDecelRate", 10) not in DECEL_CHOICES else np.full(len(x.nav_t), learned)
  limits = road_limits(x)
  next_type, next_gap = next_turns(x)

  toggles = SimpleNamespace(
    lane_changes=bool(x.param("LaneChanges", 1)), nudgeless=bool(x.param("NudgelessLaneChange", 0)), equinox_lane_change=bool(x.param("EquinoxLaneChange", 1)),
    equinox_lane_change_low_speed=x.param("EquinoxLaneChangeLowSpeed", 40), equinox_turn_desire=bool(x.param("EquinoxTurnDesire", 1)), equinox_atc=mode,
    equinox_camera=bool(x.param("EquinoxCamera", 0)), equinox_cam_decel_rate=x.param("EquinoxCamDecelRate", 16),
    equinox_turn_memory=0 if memory is None else 2)
  turn, helper = code.turn.AutoTurnControl(), code.desire.EquinoxDesireHelper()
  prompts, speed = code.atc.EquinoxAtc(), code.speed.EquinoxSpeedLimiter()
  speed.bump_log.update = lambda *a, **k: None           # it writes a file
  turn.nRoadLimitSpeed = limits[0] if len(limits) else 50.
  with_wheel = len(inspect.signature(turn.update).parameters)       # older versions do not take the wheel angle
  none = code.turn.NO_LIMIT_KPH
  start, begins = 0, 0.
  max_age = getattr(code.atc, "ATC_MSG_TIMEOUT_S", NAVI_TIMEOUT)

  cars = np.clip(np.searchsorted(x.car_t, x.model_t, side="right") - 1, 0, None)
  nav_car = np.clip(np.searchsorted(x.car_t, x.nav_t, side="right") - 1, 0, None)
  plan_car = np.clip(np.searchsorted(x.car_t, x.plan_t, side="right") - 1, 0, None)
  order = np.concatenate([x.nav_t, x.model_t, x.plan_t])
  kinds = np.concatenate([np.zeros(len(x.nav_t), int), np.ones(len(x.model_t), int), np.full(len(x.plan_t), 2)])
  index = np.concatenate([np.arange(len(x.nav_t)), np.arange(len(x.model_t)), np.arange(len(x.plan_t))])
  seq = np.argsort(order, kind="stable")

  nav_out = np.zeros((len(x.nav_t), 4), np.float32)                  # cap, target, dist, info
  nav_type = [""] * len(x.nav_t)
  model_out = np.zeros((len(x.model_t), 5), np.float32)              # desire, latch, heading, lane change state, by driver
  model_end = [""] * len(x.model_t)
  plan_out = np.zeros((len(x.plan_t), len(PLAN)), np.float32)

  sub = _Sub()
  last_nav = last_packet = -1e9
  navi, meta = None, SimpleNamespace(laneChangeState=0, laneChangeDirection=0)
  sub["equinoxModel"] = sub["frogpilotModelV2"] = SimpleNamespace(equinoxLaneChangeHoldReason=0, equinoxAutoLaneChangePending=False, equinoxTurnLatched=0)      # its name before 1.0

  for t, kind, i in zip(order[seq], kinds[seq], index[seq], strict=True):
    if kind == 0:
      n, c = x.nav[i], _car(x.car[nav_car[i]])
      dt = min(max(t - last_nav, 0.), .5) if last_nav > 0. else 0.
      last_nav = t
      turn.set_params(mode, turn_speed, turn_end, decel, slopes[i])
      packet = t - n[N["age"]]
      if n[N["age"]] >= 0. and packet > last_packet + .05:
        last_packet = packet
        turn.nRoadLimitSpeed = limits[i]              # it takes a new limit only after a few packets; the log shows when it did
        turn.update_tbt({"nRoadLimitSpeed": int(limits[i]), "nTBTDist": max(0, round(float(n[N["dist"]]) + c.vEgo * dt)),
                         "nTBTTurnType": TYPES.get(int(n[N["info"]]), -1), "nTBTDistNext": round(next_gap[i]), "nTBTTurnTypeNext": int(next_type[i])}, t)
      args = (t, c.vEgo, c.vEgo * dt, c.steeringPressed, c.steeringTorque, c.steeringAngleDeg)[:with_wheel]
      cap = turn.update(*args)
      cap = 0. if cap >= none else float(cap)
      target, far = turn.speed_target()
      nav_out[i] = cap, target, turn.xDistToTurn, turn.xTurnInfo
      nav_type[i] = turn.atcType
      navi = SimpleNamespace(atcType=turn.atcType, atcDesiredSpeed=cap, atcTargetSpeed=target, atcTargetDist=far,
                             atcTargetTurnInfo=turn.target_turn_info() if hasattr(turn, "target_turn_info") else turn.xTurnInfo,
                             xTurnInfo=turn.xTurnInfo, xDistToTurn=turn.xDistToTurn, active=int(n[N["active"]]), isHighway=bool(n[N["highway"]]), laneMemoryAhead=0, turnMemoryStart=start, turnMemoryDist=begins,   # (read by the commits cbdd9739b and before)
                             camType=int(n[N["cam_type"]]), camLimitSpeedLeftDist=int(n[N["cam_dist"]]), camLimitSpeed=int(n[N["cam_limit"]]),
                             sectionLimitSpeed=int(n[N["section_limit"]]), sectionLeftDist=int(n[N["section_dist"]]), bumpLeftDist=int(n[N["bump_dist"]]))
      sub["equinoxNavi"], sub.recv_time["equinoxNavi"] = navi, t
    elif kind == 1:
      g, p, q = x.geometry[i], x.probs[i], x.state[i]
      md = SimpleNamespace(laneLines=[_Line(g[33 * k:33 * k + 33]) for k in range(4)], laneLineProbs=p[:4],
                           roadEdges=[_Line(g[33 * k:33 * k + 33]) for k in (4, 5)],
                           position=SimpleNamespace(x=g[198:231], y=g[231:264]), meta=meta)
      if q[-1]:          # every message has come once
        c = _car(x.car[cars[i]])
        allowed = not x.alt & AOL or q[S["aol_allowed"]]
        engaged = bool(((allowed and q[S["active"]]) or q[S["aol_enabled"]]) and q[S["lateral_check"]])
        fresh = navi is not None and t - last_nav <= max_age and mode in (1, 2)
        md.meta = SimpleNamespace(desireState=p[4:])
        helper.update_frogpilot(c, bool(q[S["lat"]]), float(p[7] + p[8]), md, toggles, navi.atcType if fresh else "",
                                float(navi.xDistToTurn) if fresh else 0., lat_engaged=engaged, **({} if memory is None else {"turn_memory": start if fresh else 0}))
        meta = SimpleNamespace(laneChangeState=_int(helper.lane_change_state), laneChangeDirection=_int(helper.lane_change_direction))
        md.meta = meta
        sub["equinoxModel"] = sub["frogpilotModelV2"] = SimpleNamespace(equinoxLaneChangeHoldReason=int(helper.hold_reason),
                                                                        equinoxAutoLaneChangePending=bool(helper.auto_start_pending),
                                                                        equinoxTurnLatched=_int(helper.turn_latched))
      model_out[i] = _int(helper.desire), _int(helper.turn_latched), helper.turn_heading_deg, meta.laneChangeState, helper.turn_by_driver
      model_end[i] = helper.turn_end_reason
      if memory is not None:
        start, begins = memory(i, _int(helper.turn_latched))
      sub["modelV2"] = md
    elif navi is not None and "modelV2" in sub:
      c = _car(x.car[plan_car[i]])
      sub["carState"] = c
      diff = c.vEgoCluster - c.vEgo if c.vEgoCluster > 0. else 0.
      prompts.update(sub, t, c.vEgo, diff, bool(x.plan_long[i]), toggles)
      speed.update(sub, t, c.vEgo, diff, toggles, prompts.cap_kph, navi.atcTargetSpeed, navi.atcTargetDist)
      prompts.finish_slowdown(speed.atc_applied)
      kind_id = code.atc.PROMPT_KIND_IDS.get(prompts.lane_guide.state.get("kind"), 0)
      if kind_id == 2 and getattr(prompts.lane_guide, "known", False):
        kind_id = code.atc.KNOWN_CORNER_ID
      if getattr(prompts.lane_guide, "alone", False):
        kind_id = code.atc.KNOWN_ALONE_ID
      plan_out[i] = (prompts.prompt, kind_id, prompts.cap_kph, prompts.turn_slowdown_kph, prompts.voice_info, prompts.voice_kph, speed.cap_kph, speed.source)
  return SimpleNamespace(nav=nav_out, nav_type=nav_type, model=model_out, model_end=model_end, plan=plan_out)


def agreement(x, r):
  """How often the replay gave the car's own answer [%]. The cap counts only where one of them has one."""
  ok = x.state[:, -1] > 0
  out = {}
  if ok.any():
    out["latch"] = float(np.mean(r.model[ok, 1] == x.model[ok, M["latch"]]))
    out["desire"] = float(np.mean(r.model[ok, 0] == x.model[ok, M["desire"]]))
    turning = ok & ((r.model[:, 1] > 0) | (x.model[:, M["latch"]] > 0))
    if turning.any():
      out["latch_in_turn"] = float(np.mean(r.model[turning, 1] == x.model[turning, M["latch"]]))
  if len(x.nav_t):
    out["stage"] = float(np.mean([a == b for a, b in zip(r.nav_type, x.atc_type, strict=True)]))
    cap = x.nav[:, N["cap"]]
    has = (cap > 0) | (r.nav[:, 0] > 0)
    if has.any():
      out["cap"] = float(np.mean(np.abs(np.where(cap > 0, cap, 250.) - np.where(r.nav[:, 0] > 0, r.nav[:, 0], 250.))[has] <= 1.))
  if len(x.plan_t):
    a, b = x.plan[:, P["prompt"]], r.plan[:, P["prompt"]]
    out["prompt"] = float(np.mean(a == b))
    if ((a > 0) | (b > 0)).any():
      out["prompt_shown"] = float(np.mean((a == b)[(a > 0) | (b > 0)]))
  return {k: round(100. * v, 1) for k, v in out.items()}


def inputs(route):
  segments = available().get(route, [])
  return Inputs(route, segments)


def _check(item):
  route, now = item
  x = inputs(route)
  if not x.ok:
    return route, None, 0.
  start = time.monotonic()
  try:
    code = carcode.load(carcode.NOW if now else x.git)
  except carcode.CodeMissing:
    return route, "no code", 0.
  r = run(x, code)
  return route, agreement(x, r), time.monotonic() - start


def main():
  prefix = next((a for a in sys.argv[1:] if not a.startswith("-")), "")
  import os
  want = [(r, "--now" in sys.argv) for r, s in available().items() if r.startswith(prefix) and any(os.path.exists(path(f"{r}--{n}")) for n in s)]
  want.sort(key=lambda w: -len(available()[w[0]]))
  keys = ("latch", "latch_in_turn", "desire", "stage", "cap", "prompt", "prompt_shown")
  print("drive     " + " ".join(f"{k:>13}" for k in keys) + "   s", flush=True)
  with Pool(5, initializer=ingest.low_priority) as pool:
    for route, a, sec in pool.imap_unordered(_check, want):
      print(route[:8], " ", a if not isinstance(a, dict) else " ".join(f"{a.get(k, float('nan')):13.1f}" for k in keys), f"{sec:4.0f}", flush=True)


if __name__ == "__main__":
  main()
