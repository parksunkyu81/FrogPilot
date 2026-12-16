"""Equinox custom: stop coasting (engine braking before a stop), shadow mode (docs/equinox/stop_coast_design.md).

On this car openpilot cannot brake. The MPC plans as if it could (2.5 m/s^2 comfort brake), so it holds
speed right up to a stop and the driver brakes from there (12-15 rlogs: 10 of 12 stops, ~1.05 m/s^2).
The design lifts the pedal earlier so engine braking takes the top of the speed, and the driver brakes
the rest: coast from v down to k * v (k = 0.6 "balance"), then the driver at about 1.0 m/s^2. At
50 km/h that costs ~1.3 s per stop for ~64% of the kinetic energy.

This file is step 1 only: it finds the stop target and works out where it WOULD hold (no more
acceleration) and lift (pedal to zero), for each level, and writes one line per stop approach to
stop_coast.jsonl. Nothing it computes reaches the planner, the MPC or the pedal.

Stop target:
  * lead: a lead that is stopped (< 2 m/s) or slowing (aLeadK < -0.3) stops at
    dRel + vLead^2 / (2 * max(-aLeadK, 0.5)) - STOP_GAP_M; confirmed after 0.3 s, held 0.7 s when lost
  * model: the planned speed (modelV2.velocity) falls below 1 m/s; the stop point is the planned
    position at that time; confirmed after 0.5 s
The nearer confirmed one wins.

Lift distance for level k: coast distance from v to k*v (learned coast decel) + (k*v)^2 / (2 * 1.0)
+ 5 m. Hold distance: the balance lift distance + 3 s at the current speed.
"""
import json
import math
import os
import threading

import numpy as np

LOG_PATH = os.getenv("EQUINOX_STOP_COAST_LOG_PATH", os.path.join(os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox"), "stop_coast.jsonl"))
LOG_MAX_BYTES = 2 * 1024 * 1024

LEVELS = {"relaxed": 0.80, "balance": 0.60, "active": 0.45}   # handover speed / current speed
BALANCE = "balance"
DRIVER_BRAKE_MS2 = 1.0       # the driver finishes the stop at about this (12-15 median 1.05)
LIFT_MARGIN_M = 5.0
HOLD_LOOKAHEAD_S = 3.0

STOP_GAP_M = 4.5             # 0.8.14 PREDICTIVE_COAST_STANDSTILL_GAP_M; 12-15 stopped gaps 2.8-4.3 m
LEAD_MIN_PROB = 0.5
LEAD_STOPPED_MS = 2.0
LEAD_SLOWING_MS2 = -0.3
LEAD_DECEL_FLOOR = 0.5
# Once confirmed, a lead stop is kept while the lead is still nearly stopped or still slowing a little:
# aLeadK is noisy, and without this one real stop broke into several approaches (12-15 replay: 22 of 34
# records were a lead stop lost and found again mid-approach).
LEAD_KEEP_STOPPED_MS = 3.0
LEAD_KEEP_SLOWING_MS2 = -0.1
LEAD_CONFIRM_S = 0.3
LEAD_HOLD_S = 0.7            # 0.8.14 lead_continuity
MODEL_STOP_MS = 1.0
MODEL_CONFIRM_S = 0.5

TARGET_MAX_M = 250.0
TARGET_LOST_S = 0.3          # a stop gone this long counts as lost (step 2 will release the pedal here)
EPISODE_END_LOST_S = 2.0     # ... and this long ends the logged approach (short losses are counted, not split)
MIN_SPEED_MS = 15. / 3.6     # approaches start above 15 km/h; below that the coast is too weak to matter
STOPPED_MS = 0.3
COAST_CLIP = (0.15, 0.8)


def lift_distance(v, k, coast_fn):
  """Distance before the stop to lift the pedal so that engine braking takes v down to k*v and the
  driver brakes the rest at DRIVER_BRAKE_MS2."""
  v = max(float(v), 0.)
  vb = k * v
  d = 0.
  steps = 20
  dv = (v - vb) / steps
  for i in range(steps):
    vm = v - (i + 0.5) * dv
    a = float(np.clip(coast_fn(vm), *COAST_CLIP))
    d += vm * dv / a
  return d + vb * vb / (2. * DRIVER_BRAKE_MS2) + LIFT_MARGIN_M


def model_stop_distance(v_t, v_x, pos_x):
  """Planned position where the model's planned speed first drops below MODEL_STOP_MS, else None."""
  if len(v_x) < 2 or len(v_t) != len(v_x) or len(pos_x) != len(v_x):
    return None
  v_x = np.asarray(v_x, float)
  idx = np.nonzero(v_x < MODEL_STOP_MS)[0]
  if not len(idx):
    return None
  i = int(idx[0])
  if i == 0:
    return float(pos_x[0])   # already crawling into the stop: the stop is here, not gone
  # interpolate the crossing between i-1 and i
  v0, v1 = v_x[i - 1], v_x[i]
  f = 1. if v0 == v1 else float(np.clip((v0 - MODEL_STOP_MS) / (v0 - v1), 0., 1.))
  return float(pos_x[i - 1] + f * (pos_x[i] - pos_x[i - 1]))


def lead_stop_distance(status, prob, d_rel, v_lead, a_lead, keep=False):
  if not status or prob < LEAD_MIN_PROB:
    return None
  stopped_ms, slowing_ms2 = (LEAD_KEEP_STOPPED_MS, LEAD_KEEP_SLOWING_MS2) if keep else (LEAD_STOPPED_MS, LEAD_SLOWING_MS2)
  if v_lead < stopped_ms:
    decel = max(-a_lead, LEAD_DECEL_FLOOR)
  elif a_lead < slowing_ms2:
    decel = max(-a_lead, LEAD_DECEL_FLOOR)
  else:
    return None
  return float(d_rel + max(v_lead, 0.) ** 2 / (2. * decel) - STOP_GAP_M)


class _Confirm:
  """A source that must be seen for confirm_s before it counts, and is kept hold_s after it is lost."""
  def __init__(self, confirm_s, hold_s):
    self.confirm_s, self.hold_s = confirm_s, hold_s
    self.seen = 0.
    self.lost = 0.
    self.d = None

  def update(self, d, dt, v_ego):
    if d is not None:
      self.seen += dt
      self.lost = 0.
      if self.seen >= self.confirm_s:
        self.d = d
    else:
      self.seen = 0.
      if self.d is not None:
        self.lost += dt
        self.d -= v_ego * dt   # dead-reckon the held stop point
        if self.lost >= self.hold_s:
          self.d = None
    return self.d


class EquinoxStopCoastShadow:
  def __init__(self, log=True):
    self.log_enabled = log
    self.lead = _Confirm(LEAD_CONFIRM_S, LEAD_HOLD_S)
    self.model = _Confirm(MODEL_CONFIRM_S, 0.)
    self.odo = 0.
    self.ep = None
    self.target_d = None
    self.source = "none"
    self.phase = "none"       # balance level: none / hold / lift (what it would do now)
    self.lift_d = 0.

  # ---- per planner frame ----
  def update(self, now, dt, v_ego, long_active, gas, brake, pedal_cmd,
             lead_status, lead_prob, lead_d, lead_v, lead_a, model_v_t, model_v_x, model_pos_x, coast_fn):
    v_ego = max(float(v_ego), 0.)
    self.odo += v_ego * dt

    d_lead = self.lead.update(lead_stop_distance(lead_status, lead_prob, lead_d, lead_v, lead_a, keep=self.lead.d is not None), dt, v_ego)
    d_model = self.model.update(model_stop_distance(model_v_t, model_v_x, model_pos_x), dt, v_ego)
    cands = [(d, s) for d, s in ((d_lead, "lead"), (d_model, "model")) if d is not None and 0. <= d <= TARGET_MAX_M]
    if cands:
      self.target_d, self.source = min(cands)
    else:
      self.target_d, self.source = None, "none"

    lifts = {name: lift_distance(v_ego, k, coast_fn) for name, k in LEVELS.items()}
    self.lift_d = lifts[BALANCE]
    if self.target_d is None:
      self.phase = "none"
    elif self.target_d <= self.lift_d:
      self.phase = "lift"
    elif self.target_d <= self.lift_d + HOLD_LOOKAHEAD_S * v_ego:
      self.phase = "hold"
    else:
      self.phase = "none"

    self._episode(now, dt, v_ego, long_active, gas, brake, pedal_cmd, lifts, coast_fn)

  # ---- one record per stop approach ----
  def _episode(self, now, dt, v, long_active, gas, brake, pedal_cmd, lifts, coast_fn):
    ep = self.ep
    if ep is None:
      if self.target_d is not None and v >= MIN_SPEED_MS:
        ep = self.ep = {"t0": round(now, 1), "v0": round(v * 3.6, 1), "d0": round(self.target_d, 1), "src0": self.source,
                        "coast0": round(float(np.clip(coast_fn(v), *COAST_CLIP)), 2), "lost": 0., "dur": 0., "eng": 0.,
                        "srcs": {self.source}, "vmax": v * 3.6, "losses": 0, "brake_at_start": bool(brake)}
      else:
        return
    ep["dur"] += dt
    ep["eng"] += dt if long_active else 0.
    ep["vmax"] = max(ep["vmax"], v * 3.6)
    if self.source != "none":
      ep["srcs"].add(self.source)

    def mark(key, extra=None):
      if key not in ep:
        m = {"t": round(ep["dur"], 1), "v": round(v * 3.6, 1), "s": self.odo}
        if self.target_d is not None:
          m["d"] = round(self.target_d, 1)
          m["stop_s"] = self.odo + self.target_d   # predicted stop point (odometer)
        if extra:
          m.update(extra)
        ep[key] = m

    if self.target_d is not None:
      ep["lost"] = 0.
      if self.phase in ("hold", "lift"):
        mark("hold")
      for name, ld in lifts.items():
        if self.target_d <= ld:
          mark("lift_" + name)
    else:
      if ep["lost"] < TARGET_LOST_S <= ep["lost"] + dt:
        ep["losses"] += 1
      ep["lost"] += dt
    if brake:
      mark("brake")
    if gas:
      mark("gas")
    if pedal_cmd <= 0.01 and long_active and not brake:
      mark("pedal_zero")

    end = None
    if v < STOPPED_MS:
      end = "stopped"
    elif ep["lost"] >= EPISODE_END_LOST_S:
      end = "target_lost"
    elif ep["dur"] > 90.:
      end = "timeout"
    if end:
      self._finish(ep, end, v)
      self.ep = None

  def _finish(self, ep, end, v):
    out = {"t0": ep["t0"], "end": end, "dur": round(ep["dur"], 1), "eng_pct": round(100 * ep["eng"] / max(ep["dur"], 1e-3)),
           "v0": ep["v0"], "vmax": round(ep["vmax"], 1), "d0": ep["d0"], "src0": ep["src0"], "srcs": sorted(ep["srcs"]),
           "coast0": ep["coast0"], "v_end": round(v * 3.6, 1), "losses": ep["losses"], "brake_at_start": ep["brake_at_start"]}
    for key in ("hold", "lift_relaxed", "lift_balance", "lift_active", "brake", "gas", "pedal_zero"):
      if key in ep:
        m = dict(ep[key])
        s = m.pop("s")
        stop_s = m.pop("stop_s", None)
        if end == "stopped":
          m["to_stop_m"] = round(self.odo - s, 1)                      # actual distance from here to the stop
          if stop_s is not None:
            m["pred_err_m"] = round(stop_s - self.odo, 1)               # predicted minus actual stop point
        out[key] = m
    # an approach the balance level would have lifted for, that did not end in a stop
    out["false_lift"] = "lift_balance" in ep and end != "stopped"
    self._log(out)

  def _log(self, rec):
    if not self.log_enabled:
      return
    line = json.dumps(rec, separators=(',', ':'), ensure_ascii=False, default=lambda o: None if isinstance(o, float) and not math.isfinite(o) else str(o))

    def write():
      try:
        os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
        if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
          os.replace(LOG_PATH, LOG_PATH + ".1")
        with open(LOG_PATH, 'a') as f:
          f.write(line + "\n")
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()
