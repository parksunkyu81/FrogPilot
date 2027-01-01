#!/usr/bin/env python3
"""Drives one scene of a drive again with other steering and pedal code, and tells whether the problem is still there.

  python rerun.py 0000004c 1030.1 [--code <folder or commit>] [--before <commit>]     one scene of the problem list, on the command line

The car's own controlsd and carcontroller (drivecode.py) get the messages of the log. Up to START_S before the fault they only follow along.
From there the car moves by what they command: the logged motion, plus the measured answer of the car to the DIFFERENCE between the new and
the logged pedal and steering force. With the same commands the result is the log itself, bumps, hills and all.

What stays as it was: the plan of the model and the planner (only drawn back to the logged path when the car leaves it), the other cars and the
driver. So a scene the driver ended himself, and code outside drivecode.FILES, cannot be confirmed here.
"""
import argparse
import contextlib
import copy
import hashlib
import json
import os
import re
import sys
from collections import Counter, defaultdict
from functools import lru_cache
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import carcode
import drivecode
import events
import ingest
from config import CACHE, local_rlogs
from drive import COL, Drive, available
from score import find_turns

VERSION = 4                                   # raise it when a result changes: the kept ones are made again
DIR = os.path.join(CACHE, "rerun")
PROCESSES = 4
MAX_SCENES = 24                               # at once: 10 to 15 s each on one core
DT = .01
WARM_S, START_S, AFTER_S = 12., 6., 2.        # follow along this long, let go this long before the fault, go on this long after it

# *** the car's answer, measured on this car's logs ***
# pedal: m/s² per pedal unit (12-16..23 drives, the table of equinox_catch_up.py), after a delay, through a first order lag
PEDAL_BP = [x / 3.6 for x in (8.5, 16., 25., 37.5, 52.5, 70., 92.5)]
PEDAL_V = [11.26, 9.12, 7.97, 6.42, 4.79, 3.59, 2.84]
PEDAL_DELAY, PEDAL_LAG = .3, .3
DRAG = .03                                    # [1/s] a faster car needs more pedal: the hold pedal's slope over speed
# wheel: fitted on 109 segments from 0000002d on, all speeds, checked on the half it did not see: 1.5 s ahead it explains 61% of the wheel's way
# under 36 km/h, 57% to 72 km/h, 49% above. (The model of the low-speed turns alone, atcsim1225/plant.json, is wrong above 36 km/h.)
WHEEL = SimpleNamespace(gain=908.3, k0=.036364, k2=8.5e-5, angle=20.848, friction=.27763, lag=.221, roll=-1.936, bias=.1518, delay=.06)
# over 70 km/h that one answers a swinging wheel the wrong way: it explains nothing of the way 0.6 to 1.5 s ahead in highway sways. This one has
# mass and a friction that holds a still wheel. Fitted on 00000047, 51, 65 and 6d from 70 km/h on, sways counted 5 times; on 7 other drives:
#   part of the wheel's way explained 0.3 / 0.6 / 1 / 1.5 s ahead: sways over 90 km/h .82 .68 .78 .62 (the one above .44 -.13 .09 -.38),
#   other driving over 90 .26 .26 .27 .29 (-.29 -.44 -.52 -.66), at 80-90 .38 .43 .53 .61 (0 0 .11 .17), at 70-80 -.45 .19 .24 .29 (.35 .35 .25 .25)
WHEEL_FAST = SimpleNamespace(gain=3530., k0=.02516, k2=1.1e-4, friction=.1739, damping=13.25, roll=-2.566, bias=.2732)
FAST_BP = [70. / 3.6, 85. / 3.6]              # from the one to the other
HANDS = .9                                    # [Nm] a hand this strong on the wheel holds it
# the plan's answer to a car that is somewhere else than in the log
PLAN_V, PLAN_X = .3, .03                      # [1/s, 1/s²] less speed asked for a car that is faster and further on
PATH_S = 2.                                   # [s] the model draws its path back to the same road this far ahead
VARIANTS = {"nominal": {}, "weak": {"pedal": .8, "wheel": .85, "late": .1}, "strong": {"pedal": 1.2, "wheel": 1.15, "late": 0.}}

POLL = "selfdriveState"
INPUTS = ("liveDelay", "liveParameters", "liveTorqueParameters", "modelV2", "selfdriveState", "liveCalibration", "livePose", "longitudinalPlan", "carState",
          "carOutput", "driverMonitoringState", "onroadEvents", "driverAssistance", "frogpilotCarState", "frogpilotPlan", "frogpilotProcessState", "equinoxNavi",
          "frogpilotModelV2")
ANSWERS = ("carControl", "controlsState")


class Unavailable(Exception):
  """This scene cannot be driven again on this PC."""


def messages(route, a, b):
  """([(time, name, event)] from a to b, CarParams, FrogPilotCarParams). Slow messages before a are kept: the code needs one of each."""
  import zstandard
  log, logs = ingest.schema(), local_rlogs()
  names = sorted((s for s in logs if s.startswith(route + "--")), key=lambda s: int(s.rsplit("--", 1)[1]))
  spans = {}
  for s in names:
    try:
      with np.load(ingest.seg_path(s)) as z:
        if "empty" not in z:
          spans[s] = float(z["t"][0]), float(z["t"][-1])
    except OSError:
      continue
  use = [s for s, (x, y) in spans.items() if y > a - 1. and x < b]
  if not use:
    raise Unavailable("이 PC에 그 구간의 로그가 없습니다")
  out, last, params = [], {}, {}
  wanted = {*INPUTS, *ANSWERS, "carParams", "frogpilotCarParams"}
  for s in use:
    with open(logs[s], "rb") as f:
      raw = zstandard.ZstdDecompressor().stream_reader(f).read()
    try:
      for e in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1):
        try:
          w = e.which()
        except Exception:
          continue
        if w not in wanted:
          continue
        if w in ("carParams", "frogpilotCarParams"):
          params.setdefault(w, getattr(e, w))
          continue
        t = e.logMonoTime * 1e-9
        if t < a:
          last[w] = (t, w, e)
        elif t <= b:
          out.append((t, w, e))
    except Exception as x:              # the last segment of a drive can be cut off
      if not out:
        raise Unavailable("로그가 잘려 있습니다") from x
  if "carParams" not in params:
    raise Unavailable("로그에 차 정보가 없습니다")
  fp = params.get("frogpilotCarParams") or ingest.schemas()["custom"].FrogPilotCarParams.new_message()
  return sorted([*last.values(), *out], key=lambda q: q[0]), params["carParams"], fp


class Changed:
  """A message with some of its values replaced."""
  def __init__(self, base, **values):
    self.__dict__.update(values)
    self.__dict__["_base"] = base

  def __getattr__(self, name):
    return getattr(self._base, name)


class Actuators(Changed):
  """What the car controller fills in for carOutput; the message itself refuses the numpy numbers some versions put there."""
  def as_builder(self):
    return SimpleNamespace()


class Sub:
  """What controlsd's SubMaster gives: the last message of each service."""
  def __init__(self):
    self.data, self.recv_time, self.logMonoTime = {}, defaultdict(float), defaultdict(int)
    self.updated, self.alive, self.valid = defaultdict(bool), defaultdict(bool), defaultdict(bool)
    self.now, self.frame = 0., 0
    self.empty = {}

  def __getitem__(self, name):
    if name in self.data:
      return self.data[name]
    if name not in self.empty:
      self.empty[name] = getattr(ingest.schema().Event.new_message(**{name: [] if name == "onroadEvents" else {}}), name)
    return self.empty[name]

  def put(self, t, name, value, valid=True):
    self.data[name], self.recv_time[name], self.logMonoTime[name], self.valid[name], self.updated[name] = value, t, int(t * 1e9), valid, True

  def extend(self, _):
    return self

  def tick(self, now):
    self.now, self.frame = now, self.frame + 1
    for k, t in self.recv_time.items():
      self.alive[k] = now - t < (2.5 if k in ("liveDelay", "liveTorqueParameters", "liveCalibration") else .5)

  def all_checks(self, names):
    return all(self.alive[k] and self.valid[k] for k in names)

  all_alive = all_checks


class Car:
  """The motion: the log's own, plus the answer to the difference of the commands."""
  def __init__(self, pedal=1., wheel=1., late=0.):
    self.pedal, self.wheel, self.late = pedal, wheel, late
    self.da = self.dv = self.dx = 0.
    self.angle = self.rate = None
    self.heading = self.side = 0.
    n = int(round((max(PEDAL_DELAY, WHEEL.delay) + late) / DT)) + 2
    self.old = [(0., 0.)] * n                  # (pedal new - logged, unused), the newest last
    self.torques = [(0., 0.)] * n              # (new, logged)

  def turning(self, torque, angle, rate, v, roll, gain=1.):
    w = WHEEL
    u = torque - (w.k0 + w.k2 * v * v) * w.angle * np.tanh(angle / w.angle) + w.roll * roll + w.bias
    if abs(u) < w.friction and abs(rate) < 2.:
      return 0.
    return gain * w.gain * (u - w.friction * np.tanh((rate + 40. * u) / 8.))

  @staticmethod
  def turning_fast(torque, angle, rate, v, roll, gain=1.):
    """The wheel's acceleration [deg/s²] at highway speed. The friction stops it within a step when it can."""
    w = WHEEL_FAST
    push = gain * w.gain * (torque - (w.k0 + w.k2 * v * v) * angle + w.roll * roll + w.bias) - w.damping * rate
    hold = gain * w.gain * w.friction
    return push - float(np.clip(rate / DT + push, -hold, hold))

  def step(self, log, pedal, torque):
    """log: the logged state now. pedal, torque: what the new code sent. Moves on by DT."""
    self.old = [*self.old[1:], (pedal - log.pedal, 0.)]
    self.torques = [*self.torques[1:], (torque, log.torque)]
    v = log.v + self.dv
    # along the road
    back = int(round((PEDAL_DELAY + self.late) / DT))
    more = 0. if log.foot else self.old[-1 - back][0]
    self.da += (self.pedal * np.interp(v, PEDAL_BP, PEDAL_V) * more - DRAG * self.dv - self.da) * DT / PEDAL_LAG
    self.dv = max(self.dv + self.da * DT, -log.v)
    self.dx += self.dv * DT
    # the wheel: what the log's wheel did beyond the model's answer is given to the new one, too
    if self.angle is None or log.hand or not log.lat:
      self.angle, self.rate = log.angle, log.rate
    else:
      new, was = self.torques[-1 - int(round((WHEEL.delay + self.late) / DT))]
      fast = float(np.interp(log.v, FAST_BP, [0., 1.]))
      change = 0.
      if fast < 1.:
        rest = np.clip(log.rate + WHEEL.lag * log.accel - self.turning(was, log.angle, log.rate, log.v, log.roll), -400., 400.)
        change = (self.turning(new, self.angle, self.rate, v, log.roll, self.wheel) + rest - self.rate) * DT / WHEEL.lag
      if fast > 0.:                            # its delay is in the steps of the log already
        new, was = self.torques[-1 - int(round(self.late / DT))]
        rest = log.accel - self.turning_fast(was, log.angle, log.rate, log.v, log.roll)
        change = (1. - fast) * change + fast * (self.turning_fast(new, self.angle, self.rate, v, log.roll, self.wheel) + rest) * DT
      self.rate += change
      self.angle += self.rate * DT

  def moved(self, c, log_c, v, log_v, hand):
    """Where the car is now, seen from the log's: heading [rad] and metres to the right. A driver who steers brings it back."""
    if hand:
      self.heading = self.side = 0.
      return
    self.heading += (c * v - log_c * log_v) * DT
    self.side += self.heading * v * DT


def state(c, car, log):
  """carState as the car's sensors would give it for the car of this run."""
  turn, spin = (float(car.angle - log.angle), float(car.rate - log.rate)) if car.angle is not None else (0., 0.)
  return Changed(c, vEgo=max(0., c.vEgo + float(car.dv)), aEgo=c.aEgo + float(car.da), vEgoCluster=max(0., c.vEgoCluster + float(car.dv)),
                 steeringAngleDeg=c.steeringAngleDeg + turn, steeringRateDeg=c.steeringRateDeg + spin)


def smooth(x, n):
  k = np.ones(2 * n + 1) / (2 * n + 1)
  return np.convolve(np.pad(x, n, "edge"), k, "valid")


def recorded(events):
  """The log on the steps of controlsd: one row for every carState."""
  t, rows, cols = [], [], defaultdict(list)
  now = {"pedal": 0., "torque": 0., "accel_cmd": 0., "tq": 0., "c": 0., "dc": 0., "long": 0., "lat": 0., "i_long": 0., "i_lat": 0., "a_target": 0., "roll": 0., "zero": 0.}
  for at, w, e in events:
    if w == "carOutput":
      now["pedal"], now["torque"] = float(e.carOutput.actuatorsOutput.gas), float(e.carOutput.actuatorsOutput.torque)
    elif w == "carControl":
      q = e.carControl
      now["accel_cmd"], now["tq"], now["long"], now["lat"] = float(q.actuators.accel), float(q.actuators.torque), float(q.longActive), float(q.latActive)
    elif w == "controlsState":
      q = e.controlsState
      now["c"], now["dc"], now["i_long"] = float(q.curvature), float(q.desiredCurvature), float(q.uiAccelCmd)
      if q.lateralControlState.which() == "torqueState":
        now["i_lat"] = float(q.lateralControlState.torqueState.i)
    elif w == "longitudinalPlan":
      now["a_target"] = float(e.longitudinalPlan.aTarget)
    elif w == "liveParameters":
      now["roll"], now["zero"] = float(e.liveParameters.roll), float(e.liveParameters.angleOffsetDeg)
    elif w == "carState":
      c = e.carState
      t.append(at)
      rows.append(dict(now, v=float(c.vEgo), a=float(c.aEgo), angle=float(c.steeringAngleDeg), hand_tq=float(c.steeringTorque), pressed=float(c.steeringPressed),
                       foot=float(c.gasPressed or c.brakePressed)))
  for k in rows[0]:
    cols[k] = np.array([r[k] for r in rows])
  # an output is in the log one step after the state it answers: its value belongs to the step before
  for k in ("pedal", "torque"):
    cols[k] = np.r_[cols[k][1:], cols[k][-1:]]
  angle = smooth(cols["angle"], 4)
  cols["rate"] = smooth(np.gradient(angle, DT), 4)
  cols["accel"] = np.gradient(cols["rate"], DT)
  cols["wheel"] = cols["angle"]
  cols["angle"] = angle - cols["zero"]
  return np.array(t), cols


def drive(code, data, begin, variant=None, closed=True):
  """Runs the code over the events. Until `begin` it follows the log, from there the car answers to it. {name: value per carState}"""
  events, CP, FPCP = data
  t, log = recorded(events)
  start = int(np.searchsorted(t, begin))
  if start < 100:
    raise Unavailable("장면 앞의 기록이 너무 짧습니다")
  car, sm, now = Car(**(variant or {})), Sub(), SimpleNamespace(t=0.)
  for _, w, e in events:                      # the settings the car had, before the controller is made
    if w == "frogpilotProcessState" and e.frogpilotProcessState.frogpilotToggles:
      code.current.toggles, text = drivecode.toggles(e.frogpilotProcessState.frogpilotToggles), str(e.frogpilotProcessState.frogpilotToggles)
      break
  else:
    raise Unavailable("로그에 설정이 없습니다")

  cd = code.controlsd
  cd.time = SimpleNamespace(monotonic=lambda: now.t)
  controls = _controls(code, CP, FPCP, sm)
  CI = code.interface(CP, FPCP)
  cc_out, last_cc, k = controls.CP and None, None, -1
  output = SimpleNamespace(gas=0., torque=0., steeringAngleDeg=0.)
  out = {n: np.zeros(len(t)) for n in ("v", "a", "wheel", "c", "dc", "accel_cmd", "tq", "torque", "pedal", "a_target", "dx", "side", "i_long", "i_lat")}
  cs_now, path_dc = None, 0.
  del cc_out

  for at, w, e in events:
    now.t = at
    if w in ANSWERS or w == "carOutput":
      continue
    if w == "carState":
      k += 1
      loose = closed and k > start
      here = SimpleNamespace(**{n: log[n][k] for n in ("v", "pedal", "torque", "foot", "angle", "rate", "accel", "lat", "roll")},
                             hand=log["pressed"][k] > 0 or abs(log["hand_tq"][k]) > HANDS)
      c = e.carState
      cs_now = state(c, car, here) if loose else c
      sm.put(at, "carState", cs_now, e.valid)
      sm.put(at, "carOutput", SimpleNamespace(actuatorsOutput=output))
      # card: the command of the step before goes to the car
      if last_cc is not None:
        _hand_over(CI, sm, cs_now)
        CI.CC.frogpilot_toggles = code.current.toggles
        sent, _ = CI.CC.update(last_cc, CI.CS, int(at * 1e9))
        output = SimpleNamespace(gas=float(sent.gas), torque=float(sent.torque), steeringAngleDeg=0.)
      if k < start:                          # follow along: the outputs are the log's
        CI.CC.equinox_pedal_last, CI.CC.equinox_pedal_out = here.pedal, here.pedal
        CI.CC.apply_torque_last = int(round(here.torque * CI.CC.params.STEER_MAX))
      if k >= start and closed:
        car.step(here, output.gas, output.torque)
      for n, x in (("v", cs_now.vEgo), ("a", cs_now.aEgo), ("wheel", cs_now.steeringAngleDeg), ("pedal", output.gas), ("torque", output.torque), ("dx", car.dx), ("side", car.side)):
        out[n][k] = x
      continue
    if w == "longitudinalPlan" and closed and k > start:
      p = e.longitudinalPlan
      sm.put(at, w, Changed(p, aTarget=float(np.clip(p.aTarget - PLAN_V * car.dv - PLAN_X * car.dx, -3.5, 2.))), e.valid)
    elif w == "modelV2" and closed and k > start:
      m = e.modelV2
      v = max(cs_now.vEgo, 3.)
      ahead = v * PATH_S
      path_dc = -2. * (car.heading / ahead + car.side / ahead ** 2)
      sm.put(at, w, Changed(m, action=Changed(m.action, desiredCurvature=float(m.action.desiredCurvature + path_dc))), e.valid)
    else:
      if w == "frogpilotProcessState":
        new = str(e.frogpilotProcessState.frogpilotToggles)
        if new and new != text:
          code.current.toggles, text = drivecode.toggles(new), new
      sm.put(at, w, getattr(e, w), e.valid)
    if w != POLL or k < 0:
      continue
    # controlsd: one step
    sm.tick(at)
    controls.update()
    CC, lac = controls.state_control()
    controls.publish(CC, lac)
    done = CC.as_reader()
    last_cc = Changed(done, actuators=Actuators(done.actuators))
    if k < start:
      controls.LoC.pid.i = log["i_long"][min(k + 1, len(t) - 1)]
      if hasattr(controls.LaC, "pid"):
        controls.LaC.pid.i = log["i_lat"][min(k + 1, len(t) - 1)]
    elif closed:
      car.moved(controls.curvature, log["c"][min(k + 1, len(t) - 1)], cs_now.vEgo, log["v"][k], here.hand)
    for n, x in (("c", controls.curvature), ("dc", controls.desired_curvature), ("accel_cmd", CC.actuators.accel), ("tq", CC.actuators.torque),
                 ("a_target", sm["longitudinalPlan"].aTarget), ("i_long", controls.LoC.pid.i), ("i_lat", getattr(getattr(controls.LaC, "pid", None), "i", 0.))):
      out[n][k] = x
    for n in sm.updated:
      sm.updated[n] = False
  return SimpleNamespace(t=t, start=start, log=log, new=out)


def _controls(code, CP, FPCP, sm):
  """controlsd.Controls with this CarParams and these messages."""
  cd = code.controlsd
  given = {"CarParams": CP, "FrogPilotCarParams": FPCP}
  cd.Params = lambda *a, **k: SimpleNamespace(get=lambda key, **_: given.get(key), get_bool=lambda *_: False, put=lambda *a: None)
  cd.messaging.SubMaster = lambda *a, **k: sm
  sm.update = lambda *a: None
  return cd.Controls()


def _hand_over(CI, sm, cs):
  """What card.py gives the car controller at every step."""
  fpp, alive = sm["frogpilotPlan"], sm.alive["frogpilotPlan"]
  CI.CS.out = cs
  CI.CS.equinox_main_paused = bool(sm["frogpilotCarState"].pauseLongitudinal)
  CI.CS.loopback_lka_steering_cmd_ts_nanos, CI.CS.loopback_lka_steering_cmd_updated = 1, False
  CI.CS.cam_lka_steering_cmd_counter = 3
  CI.CS.pt_lka_steering_cmd_counter = CI.CS.buttons_counter = 0
  CI.CS.cruise_main_off_seen, CI.CS.pscm_status = False, defaultdict(int)
  q = CI.CC
  if hasattr(q, "set_equinox_plan"):
    q.set_equinox_plan(fpp.equinoxPedalRiseScale, fpp.equinoxLeadDistance, fpp.equinoxLeadVRel)
  if hasattr(q, "set_equinox_launch"):
    q.set_equinox_launch(fpp.equinoxLaunchActive and alive, fpp.equinoxLaunchFloor, fpp.equinoxLaunchBoostFactor, fpp.equinoxLaunchCap, fpp.equinoxStandstillGo and alive)
  if hasattr(q, "set_equinox_engine_brake"):
    q.set_equinox_engine_brake(fpp.equinoxEbStrength if fpp.equinoxEbActive and alive else 0., fpp.equinoxEbDepth)


# *** is the problem still there? ***

JUDGED = ("track", "center", "shake", "jerk", "close", "hard")          # the car's own doing: the rule of events.py is asked again
SHOWN = ("gas", "brake", "steer", "help")                                # the driver ended it: only what the car did until then can be compared
KINDS = (*JUDGED, *SHOWN)
STATES = {"fixed": "해결", "still": "그대로", "unsure": "확실하지 않음", "early": "다시 나지 않음", "driver": "판정 안 함", "failed": "돌려 보지 못함"}
FILE_RE = re.compile(r"[0-9a-f]{12}--[0-9a-f]{12}")
NEAR_S = 1.                                   # an event found again may begin or end this much earlier or later
SAME = {"v": .05, "a": .03, "side": .02}       # [m/s, m/s², m/s² sideways] rms: less than this is the same drive
# the plan was drawn from where the log's car was: a car that is this far from there would have got another one
AWAY = {"side": 1., "dx": 10.}                # [m] to the side, further on along the road
SERIES = 10                                   # every 10th step goes to the window: 10 Hz


@lru_cache(1)
def whole(route):
  d = Drive(route, available()[route])
  return d, find_turns(d)


def found(route, r, new):
  """What events.py finds in the scene, in the log's motion or in the new one."""
  all_, turns = whole(route)
  d = copy.copy(all_)
  a, b = np.searchsorted(d.t, (r.t[0], r.t[-1]))
  d.t, d.m, d.gap, d.dt, d.dist = d.t[a:b], d.m[a:b].copy(), d.gap[a:b], d.dt[a:b], d.dist[a:b]
  if new:
    i = np.searchsorted(r.t, d.t, side="right") - 1
    on = i >= r.start
    for col, name in (("v", "v"), ("a", "a"), ("wheel", "wheel"), ("c", "c"), ("dc", "dc"), ("accel_cmd", "accel_cmd"), ("tq", "tq")):
      d.m[on, COL[col]] = r.new[name][i[on]]
    d.m[on, COL["lead_d"]] -= r.new["dx"][i[on]]
    for col in ("ly1", "ly2"):
      d.m[on, COL[col]] -= r.new["side"][i[on]]
  return events.detect(d, [q for q in turns if q["end"] > d.t[0] and q["t"] < d.t[-1]])


def numbers(m, r, new):
  """What the car did by itself until the driver took over, in the log's motion or in the new one."""
  t = r.t
  if m["kind"] in ("gas", "brake"):
    s = (t > m["from"] - 2.) & (t <= m["from"])
    return {"a": float(new["a"][s].mean()), "cmd": float(new["accel_cmd"][s].mean()), "kph": float(new["v"][s][-1] * 3.6)}
  s = (t >= m["from"]) & (t <= m["to"]) & (r.log["lat"] > 0)
  if not s.any():
    return {}
  return {"force": float(np.mean(-new["torque"][s] * np.sign(new["dc"][s])))}


def name_of(m, code):
  """One result per scene and code."""
  return hashlib.sha1(f"{VERSION} {m['kind']}@{m['route']}@{m['from']:.1f}@{m['to']:.1f}".encode()).hexdigest()[:12] + "--" + code


def load(m, code):
  return read(name_of(m, code))


def read(name):
  try:
    with open(os.path.join(DIR, name + ".json"), encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def enough(m, code, full):
  got = load(m, code)
  return bool(got and "series" in got and (not full or m["kind"] not in JUDGED or len(got["variants"]) == len(VARIANTS)))


def scene(m, root, full):
  """The scene driven by the code in the folder root: {variants: {name: [text of the problem or None, [[kind, text] of others]]}, log, cause, numbers, series}.
  cause: why the code cannot help it (causes.py), by what this code did in the scene.
  full: also with a car that answers weaker and stronger than measured."""
  data = messages(m["route"], m["from"] - START_S - WARM_S, m["to"] + AFTER_S)
  begin, out = m["from"] - START_S, {"variants": {}, "away": dict.fromkeys(AWAY, 0.)}

  def seen(r, new):
    all_ = [e for e in found(m["route"], r, new) if e["kind"] in KINDS]
    near = [e for e in all_ if e["kind"] == m["kind"] and e["from"] < m["to"] + NEAR_S and e["to"] > m["from"] - NEAR_S]
    if new and name == "nominal":
      out["cause"] = near[0]["cause"] if near else None
    return near[0]["text"] if near else None, [[e["kind"], e["text"]] for e in all_ if e["kind"] in JUDGED and e not in near and e["from"] >= begin]

  for name in VARIANTS if full and m["kind"] in JUDGED else ("nominal",):
    r = drive(drivecode.load(root), data, begin, VARIANTS[name])
    out["variants"][name] = seen(r, True)
    until = r.t <= m["to"]
    out["away"] = {k: max(x, float(np.abs(r.new[k][until]).max())) for k, x in out["away"].items()}
    if name != "nominal":
      continue
    out["log"], out["numbers"], out["log_numbers"] = seen(r, False), numbers(m, r, r.new), numbers(m, r, r.log)
    side = {k: x["c"] * x["v"] ** 2 for k, x in (("log", r.log), ("new", r.new))}
    after = slice(r.start, None)
    rms = lambda x, y: float(np.sqrt(np.mean((x[after] - y[after]) ** 2)))
    out["moved"] = {"v": rms(r.new["v"], r.log["v"]), "a": rms(r.new["a"], r.log["a"]), "side": rms(side["new"], side["log"])}
    out["foot"] = bool((r.log["foot"][(r.t >= m["from"]) & (r.t <= m["to"])] > 0).any())
    every = slice(r.start, None, SERIES)
    out["series"] = {k: np.round(x[every], n).tolist() for k, x, n in (
      ("t", r.t, 2), ("kph", r.new["v"] * 3.6, 2), ("a", r.new["a"], 3), ("cmd", r.new["accel_cmd"], 3), ("side", side["new"], 3), ("plan", r.new["dc"] * r.new["v"] ** 2, 3),
      ("torque", r.new["torque"], 3), ("pedal", r.new["pedal"], 3))}
  return out


def _job(item):
  m, root, code, full = item
  try:
    with contextlib.redirect_stdout(None), contextlib.redirect_stderr(None):      # the car's code prints
      out = scene(m, root, full)
    text = json.dumps(out, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
  except Exception as e:                      # also a mistake in the changed code: it must be seen, not hidden
    crash = not isinstance(e, Unavailable)
    text = json.dumps({"failed": f"코드가 오류로 멈춤: {type(e).__name__}: {e}"[:300] if crash else str(e), "crash": crash}, ensure_ascii=False)
  os.makedirs(DIR, exist_ok=True)
  target = os.path.join(DIR, name_of(m, code) + ".json")
  tmp = f"{target}.{os.getpid()}.tmp"
  with open(tmp, "w", encoding="utf8") as f:
    f.write(text)
  os.replace(tmp, target)


def run_all(work, progress=None):
  """work: [(moment, version, full)]. Drives every scene with that version of the code, unless it is there already. The code id of each,
  None where this PC does not have the version."""
  ids, jobs, out = {}, {}, []
  for m, rev, full in work:
    if rev not in ids:
      try:
        root = drivecode.folder(rev).replace("\\", "/")
        ids[rev] = root, drivecode.code_id(root)
      except carcode.CodeMissing:
        ids[rev] = None, None
    root, code = ids[rev]
    out.append(code)
    if code and m["kind"] in KINDS and not enough(m, code, full):
      key = name_of(m, code)
      jobs[key] = ({k: m[k] for k in ("kind", "route", "from", "to")}, root, code, full or key in jobs and jobs[key][3])
  if jobs:
    order = sorted(jobs.values(), key=lambda j: (not j[3], j[0]["route"], j[2]))        # the long ones first
    with Pool(min(PROCESSES, len(jobs)), initializer=ingest.low_priority) as pool:
      for i, _ in enumerate(pool.imap_unordered(_job, order), 1):
        if progress:
          progress(i, len(jobs))
  if any(root and drivecode.code_id(root) != code for root, code in ids.values()):
    raise Unavailable("돌리는 동안 코드가 바뀌었습니다. 다시 눌러 주세요")
  return out


def with_code(moments, rev=carcode.NOW, progress=None):
  """The scenes with the code of a folder against the code each drive had: [row]. That code is run too, where this PC can: a problem that does
  not come back even with it says nothing about the change. Where it cannot (an old drive), the drive itself is what it is compared with."""
  codes = run_all([w for m in moments for w in ((m, m["git"] or "-", False), (m, rev, True))], progress)
  return [row(m, before if before and enough(m, before, False) else None, after) for m, before, after in zip(moments, codes[::2], codes[1::2], strict=True)]


def row(m, before, after):
  """What the window shows of a scene. before, after: code ids; before None: the drive itself."""
  return {"key": m["key"], "moment": m, "file": name_of(m, after), **verdict(m, before, after)}


def verdict(m, before, after):
  """{state, was, now, text, new: [problems that were not there before]}"""
  a, b = before and load(m, before), load(m, after)
  if not b or "failed" in b or (before and (not a or "failed" in a)):
    # crash: the new code stops with an error where the one before it ran
    return {"state": "failed", "was": None, "now": None, "new": [], "crash": bool(b and b.get("crash") and a and "failed" not in a), "text": (b or {}).get("failed") or (a or {}).get("failed") or "결과가 없습니다"}
  was, others = a["variants"]["nominal"] if before else b["log"]
  now, more = b["variants"]["nominal"]
  same, had = _alike(a, b), Counter(k for k, _ in others)
  kinds = Counter(k for k, _ in more)
  out = {"was": was, "now": now, "new": [] if same else [text for k, text in more if kinds[k] > had[k]]}
  if m["kind"] in SHOWN:
    # another push of the car would have made the driver steer or press otherwise: no new problem can be told from it
    return {**out, "new": [], "state": "driver", "text": _compared(m, (a["numbers"] if before else b["log_numbers"]), b["numbers"])}
  if m["kind"] == "hard" and b["foot"]:
    return {**out, "state": "driver", "text": "운전자가 브레이크를 밟은 감속이라 코드로 달라지지 않습니다"}
  if was is None and now is not None and not same:
    return {**out, "state": "still", "text": f"고치기 전 코드로는 나지 않는데 고친 코드로 납니다: {now}"}
  if was is None:
    return {**out, "state": "early", "text": "고치기 전 코드로 다시 돌려도 나지 않아 비교할 수 없습니다. 기준값에 겨우 걸렸거나 이미 고쳐진 장면입니다"}
  if same:
    return {**out, "state": "still", "text": f"{was}. 고친 코드가 이 장면에서 차의 움직임을 바꾸지 않았습니다"}
  note = "" if before else ". 그때 코드는 이 PC에서 돌지 않아 그때 기록과 비교했습니다"
  if far := [f"{'옆으로' if k == 'side' else '앞뒤로'} {b['away'][k]:.1f}m" for k in AWAY if b["away"][k] > AWAY[k]]:
    return {**out, "new": [], "state": "unsure", "text": f"{was} → {now or '없어짐'}. 다만 차가 그때 자리에서 {', '.join(far)}까지 벗어나, 그때의 경로 계획으로는 정확히 알 수 없습니다{note}"}
  hits = [v[0] is not None for v in b["variants"].values()]
  if not any(hits):
    return {**out, "state": "fixed", "text": f"{was} → 없어짐{note}"}
  if all(hits):
    return {**out, "state": "still", "text": f"{was} → {now}{note}"}
  return {**out, "state": "unsure", "text": f"{was} → {now or '없어짐'}. 다만 차가 조금 다르게 반응하면 결과가 달라집니다{note}"}


def _alike(a, b):
  """Did the car do the same with both codes? a None: with the drive itself."""
  if a is None:
    return all(b["moved"][k] < SAME[k] for k in SAME)
  x, y = a["series"], b["series"]
  n = min(len(x["t"]), len(y["t"]))
  rms = lambda k: float(np.sqrt(np.mean((np.array(x[k][:n]) - np.array(y[k][:n])) ** 2)))
  return rms("kph") / 3.6 < SAME["v"] and rms("a") < SAME["a"] and rms("side") < SAME["side"]


def _compared(m, a, b):
  if not a or not b:
    return "운전자가 끝낸 장면이라, 견줄 수 있는 구간이 없습니다"
  one = lambda k, f: f"{a[k]:{f}} → {b[k]:{f}}"
  if m["kind"] in ("gas", "brake"):
    return f"밟기 직전 2초 비교: 가속도 {one('a', '+.2f')}m/s², 가속 명령 {one('cmd', '+.2f')}m/s², 속도 {one('kph', '.1f')}km/h"
  return f"도는 쪽으로 준 조향 힘 {one('force', '.2f')} (최대 1)"


def moments_at(prefix, t):
  """The problems of the list at this time, those of the navigation turns apart (judge.py)."""
  import problems
  import score
  near = [{**m, "kind": p["id"], "title": p["title"]} for p in problems.collect(score.score_all(), {}) for m in p["moments"] if m["route"].startswith(prefix) and abs(m["t"] - t) < 1.]
  return [m for m in near if m["kind"] in KINDS]


def show(rows):
  for r in rows:
    print(f"{r['moment']['route'][:8]} {r['moment']['t']:.1f} {r['moment']['kind']}: {STATES[r['state']]} | {r['text']}")
    for x in r["new"]:
      print("  새로 생긴 문제: " + x)


def main():
  p = argparse.ArgumentParser()
  p.add_argument("route")
  p.add_argument("t", type=float)
  p.add_argument("--code", default=carcode.NOW)
  p.add_argument("--before", help="compare with this version, not with the one the drive had")
  a = p.parse_args()
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  got = moments_at(a.route, a.t)
  if not got:
    sys.exit("이 시각에 다시 돌려 볼 문제가 없습니다")
  show(with_code([{**m, "git": a.before or m["git"]} for m in got], a.code))


if __name__ == "__main__":
  main()
