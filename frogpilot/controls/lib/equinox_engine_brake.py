"""Equinox custom: engine braking with the comma pedal, in D (docs/equinox/engine_brake_activation_design.md).

openpilot cannot brake on this car. When the driver is likely to brake soon, the pedal first stops adding speed and is
then eased, in proportion to how sure the cue is, so that engine braking takes some of the work off the brakes. It never
takes the pedal fully off: the feature that did (removed 2026-12-22) was unpleasant to drive with.

This module decides the strength s (0..1), 20 Hz in the planner:
  p = chance that the driver brakes within 3 s: 29 inputs, logistic, equinox_engine_brake_model.json
  r = deceleration needed behind the lead / the engine braking there is
  s = max((p - 0.15) / 0.35, (r - 0.45) / 0.75), filtered
  p counts from 0.40 instead while the plan accelerates with no lead within 4 s. The car's own acceleration raises p, so
  at 0.15 the ceiling switched itself on and off every 2 s on an empty road (12-24 evening drives). r is unchanged.
  Places the driver braked at before (equinox_brake_places.py) are one more cue: s = the place's strength while p >= PLACE_PROB,
  or FREE_PLACE_PROB on that free road.
  It starts over s = 0.15 (p over 0.20, or 0.45 on that free road; r over 0.56) and ends under 0.05.
The GM carcontroller turns it into a pedal ceiling, hold pedal x (1 - depth x s), and controlsd keeps the accel
integrator from winding up under it. The ceiling can only lower the pedal.
On a free road the depth is 0 unless the plan itself slows down: the car stops adding speed but is not slowed.

Off still works out s and logs it (nothing reaches the pedal), one line per activation in engine_brake.jsonl.

Replay of 12-21/22/23: friction brake energy -5.4 / -5.7 / -6.0 % at Balanced, 16-28 s lost per engaged hour.
About half of the activations are not followed by a brake, which is why the pedal is only eased.
"""
import json
import math
import os
import threading
from collections import deque

import numpy as np

LOG_PATH = os.getenv("EQUINOX_ENGINE_BRAKE_LOG_PATH", os.path.join(os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox"), "engine_brake.jsonl"))
LOG_MAX_BYTES = 2 * 1024 * 1024
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "equinox_engine_brake_model.json")

OFF, RELAXED, BALANCED, ACTIVE = range(4)   # EquinoxEngineBrakeLevel
DEPTH = {OFF: 0., RELAXED: 0., BALANCED: 0.35, ACTIVE: 0.5}   # share of the hold pedal taken away at s = 1
FALL_TAU_S = {OFF: 0.6, RELAXED: 0.6, BALANCED: 0.6, ACTIVE: 1.0}
RISE_TAU_S = 0.25
ON_STRENGTH = 0.05          # engine braking ends under this
START_STRENGTH = 0.15       # and starts over this: weak cues switched it on and off within 3 s (12-24/25 drives)

P_RANGE = (0.15, 0.50)
R_RANGE = (0.45, 1.20)
FREE_P_START = 0.40         # in place of P_RANGE[0] while accelerating on a free road; as wide a ramp
FREE_GAP_S = 4.
FREE_PLAN_ACCEL = 0.1       # m/s^2
# On a free road the speed is only held while the plan asks for more than this. 2026-12-30, Balanced: a remembered place slowed the car from 36 to
# 26 km/h towards a green light with nobody ahead, which the owner found alien. Neither the places nor p know the light's colour. Replay of
# 12-26..29, all cues: 6.5 % of the friction energy saved, 8.5 % before; with places only behind a lead 2.6 %
FREE_HOLD_ACCEL = -0.1      # m/s^2
MIN_SPEED_MS = 25. / 3.6
# The driver braked here on most of the drives before: counts once the model sees some chance too. Replay of 12-26..29: with it the place saves
# 5.1 % more friction energy for 30 s an engaged hour; a lower P_RANGE alone costs 77 s for that (docs/equinox/brake_places_design.md)
PLACE_PROB = 0.12
# ... and more of a chance while accelerating on a free road. 2026-12-30, 65~67: held there 16 times, followed by the gas 5 times and the brake 4.
# Replay of 12-26..29, Balanced, the places alone, energy saved / lost an engaged hour: 0.12 5.4 % / 32 s, 0.25 3.6 % / 17 s, 0.40 1.8 % / 8 s
FREE_PLACE_PROB = 0.25
LEAD_OPENING_MS = 0.5       # the lead is pulling away: catching up has the pedal (equinox_catch_up.py)

GRAVITY = 9.81
STOP_GAP_M = 5.
REACTION_S = 0.6
DECEL_CLIP = (0.1, 1.2)
# the engine braking the model was trained with (r as an input). Fixed: the learned table is only for the r cue
MODEL_DECEL_BP = (0., 3., 6., 8.3, 11., 30.)
MODEL_DECEL_V = (0.1, 0.12, 0.29, 0.48, 0.48, 0.5)

LV_HISTORY = 20              # frames, 1 s
OUTCOME_GAS_S = 4.
OUTCOME_BRAKE_S = 6.

INPUTS = ('v', 'has', 'ld', 'lv', 'la_lead', 'need', 'r', 'hw', 'ittc', 'dm1', 'dm2', 'dm4', 'dm6', 'mdes', 'bd0', 'bd1', 'bd2', 'bd4',
          'gd1', 'b3_1', 'dl2', 'dl4', 'l0a', 'l2v', 'l2gap', 'at', 'a', 'lv_1s', 'pitch')


def _clip(x, lo, hi):
  return min(max(x, lo), hi)


def needed_decel(v_ego, d_rel, v_rel, a_lead):
  """Deceleration that keeps the gap behind this lead, m/s^2."""
  return max(-v_rel, 0.) ** 2 / (2. * max(d_rel - STOP_GAP_M - REACTION_S * v_ego, 1.)) + 0.5 * max(-a_lead, 0.)


def needed_ratio(need, coast, pitch):
  return min(need / _clip(coast + GRAVITY * math.sin(pitch), *DECEL_CLIP), 3.)


def free_road(v_ego, lead):
  return not lead[0] or lead[1] > FREE_GAP_S * v_ego


def speeding_up_freely(v_ego, a_target, lead):
  return free_road(v_ego, lead) and a_target > FREE_PLAN_ACCEL


def prob_start(v_ego, a_target, lead):
  """The chance of a brake at which engine braking starts."""
  return FREE_P_START if speeding_up_freely(v_ego, a_target, lead) else P_RANGE[0]


def place_prob(v_ego, a_target, lead):
  """The chance of a brake from which a remembered place counts."""
  return FREE_PLACE_PROB if speeding_up_freely(v_ego, a_target, lead) else PLACE_PROB


class BrakeModel:
  def __init__(self, path=MODEL_PATH):
    with open(path) as f:
      m = json.load(f)
    if tuple(m["inputs"]) != INPUTS:
      raise ValueError("equinox_engine_brake_model.json does not match INPUTS")
    self.mean, self.scale, self.weight = (np.array(m[k], dtype=float) for k in ("mean", "scale", "weight"))
    if not all(x.shape == (len(INPUTS),) and np.all(np.isfinite(x)) for x in (self.mean, self.scale, self.weight)) or np.any(self.scale <= 0.):
      raise ValueError("equinox_engine_brake_model.json: bad numbers")
    self.bias = float(m["bias"])

  def predict(self, x):
    z = np.clip((np.asarray(x, dtype=float) - self.mean) / self.scale, -5., 5.)
    return 1. / (1. + math.exp(-_clip(float(z @ self.weight) + self.bias, -50., 50.)))


def model_inputs(v_ego, a_ego, pitch, a_target, lead, lead_two, leads_v3, model_v_t, model_v_x, model_accel,
                 brake_probs, gas_probs, hard_brake_probs, v_rel_1s_ago):
  """The 29 inputs in training order (rlog_week/scripts/ebrake_ml.py feats), or None when the driving model's part is
  missing. lead / lead_two: (status, dRel, vRel, aLeadK). leads_v3: (prob, v now, a now, v in 2 s, v in 4 s) of leadsV3[0]."""
  if len(model_v_x) < 2 or len(model_v_t) != len(model_v_x) or len(brake_probs) < 5 or len(gas_probs) < 2 or \
     len(hard_brake_probs) < 2 or leads_v3 is None:
    return None
  has, d_rel, v_rel, a_lead = lead
  need = needed_decel(v_ego, d_rel, v_rel, a_lead) if has else 0.
  r = needed_ratio(need, float(np.interp(v_ego, MODEL_DECEL_BP, MODEL_DECEL_V)), pitch)
  dm = np.interp((1., 2., 4., 6.), model_v_t, model_v_x) - v_ego
  prob, lead_v0, lead_a0, lead_v2, lead_v4 = leads_v3
  seen = prob > 0.5
  has2, d_rel2, v_rel2, _ = lead_two
  return [v_ego, float(has), d_rel if has else 100., v_rel if has else 0., a_lead if has else 0., need, r,
          min(d_rel / max(v_ego, 1.), 6.) if has else 6., _clip(-v_rel / max(d_rel, 2.), -0.5, 0.8) if has else 0.,
          *dm, model_accel, brake_probs[0], brake_probs[1], brake_probs[2], brake_probs[4], gas_probs[1], hard_brake_probs[1],
          lead_v2 - lead_v0 if seen else 0., lead_v4 - lead_v0 if seen else 0., lead_a0 if seen else 0.,
          v_rel2 if has2 else 0., min(d_rel2 - d_rel, 60.) if has2 else 60., a_target, a_ego,
          _clip(v_rel - v_rel_1s_ago, -4., 4.) if has else 0., pitch]


class EquinoxEngineBrake:
  def __init__(self, log=True, model=None):
    self.model = model or BrakeModel()
    self.log_enabled = log
    self.strength = 0.
    self.prob = 0.
    self.ratio = 0.
    self.depth = 0.
    self.active = False       # the pedal ceiling is in force
    self.inputs = None        # of this frame, for equinox_free_accel.py
    self.place_open = False   # a place would count now, were there one
    self.place_cue = False    # a place the driver brakes at asks for engine braking, whether it is used or only logged
    self.place_leads = False  # ... it is used and asks for more than the other cues
    self.last_held_t = -1e9   # ... and the request was over it, so the pedal was really held down
    self.v_rel_history = deque(maxlen=LV_HISTORY)
    self.run = None           # the activation going on, for the log
    self.ended = []           # activations over, waiting for what the driver does

  def eased_recently(self, now):
    """The ceiling holds the pedal down or let go under OUTCOME_GAS_S ago: a gas press then answers engine braking, so it
    must not teach the pedal level (AUTO) or the following gap. An activation that never touched the pedal does not count
    (2026-12-25: 22% of the engaged time taught nothing, 5% with the pedal really held)."""
    return now - self.last_held_t < OUTCOME_GAS_S

  def reset(self):
    self.strength = self.prob = self.ratio = 0.
    self.active = self.place_open = self.place_cue = self.place_leads = False

  def update(self, now, dt, level, allowed, v_ego, a_ego, gas, brake, pitch, a_target, lead, lead_two, leads_v3, model_v_t, model_v_x,
             model_accel, brake_probs, gas_probs, hard_brake_probs, pedal_cmd, coast_fn, held=False, place=0., use_place=False):
    """Once per planner frame. allowed: openpilot has the pedal, in D, with fresh messages. pitch: None when not known.
    held: frogpilotCarState.equinoxEbHolding, the ceiling holds the pedal down.
    place: equinox_brake_places strength (0..1). use_place: False works out place_cue for the log and nothing else."""
    if held:
      self.last_held_t = now
    level = level if level in DEPTH else OFF
    self.depth = 0. if free_road(v_ego, lead) and a_target > FREE_HOLD_ACCEL else DEPTH[level]
    v_rel_1s_ago = self.v_rel_history[0] if len(self.v_rel_history) == LV_HISTORY else 0.
    self.v_rel_history.append(float(lead[2]))

    x = None
    if allowed and not gas and not brake and pitch is not None:
      x = model_inputs(v_ego, a_ego, pitch, a_target, lead, lead_two, leads_v3, model_v_t, model_v_x, model_accel,
                       brake_probs, gas_probs, hard_brake_probs, v_rel_1s_ago)
    self.inputs = x
    if x is None or not all(math.isfinite(q) for q in x):
      self.reset()
    else:
      self.prob = self.model.predict(x)
      self.ratio = needed_ratio(x[INPUTS.index('need')], coast_fn(v_ego), pitch) if lead[0] else 0.
      want = max((self.prob - prob_start(v_ego, a_target, lead)) / (P_RANGE[1] - P_RANGE[0]),
                 (self.ratio - R_RANGE[0]) / (R_RANGE[1] - R_RANGE[0]))
      self.place_open = self.prob >= place_prob(v_ego, a_target, lead)
      place = _clip(place, 0., 1.) if self.place_open else 0.
      if v_ego < MIN_SPEED_MS or (lead[0] and lead[2] > LEAD_OPENING_MS):
        want = place = 0.
        self.place_open = False
      want = _clip(want, 0., 1.)
      self.place_cue = place > START_STRENGTH
      self.place_leads = use_place and self.place_cue and place > want
      if use_place:
        want = max(want, place)
      tau = RISE_TAU_S if want > self.strength else FALL_TAU_S[level]
      self.strength += (want - self.strength) * min(dt / tau, 1.)
      self.active = level != OFF and self._on()

    self._follow(now, level, v_ego, gas, brake, lead, pedal_cmd)

  def _on(self):
    """self.run is the activation going on, so it also remembers which of the two thresholds counts."""
    return self.strength > (START_STRENGTH if self.run is None else ON_STRENGTH)

  # ---- one line per activation, with what the driver did about it ----
  def _follow(self, now, level, v_ego, gas, brake, lead, pedal_cmd):
    on = self._on()
    run = self.run
    if on and run is None:
      self.run = {"t": now, "level": level, "v": v_ego, "p": self.prob, "r": self.ratio, "s": self.strength, "ped0": pedal_cmd,
                  "ped": pedal_cmd, "lead": bool(lead[0]), "end": None, "v1": v_ego, "gas": None, "brake": None}
    elif on:
      run["p"], run["r"], run["s"] = max(run["p"], self.prob), max(run["r"], self.ratio), max(run["s"], self.strength)
      run["ped"] = min(run["ped"], pedal_cmd)
      run["v1"] = v_ego
    elif run is not None:
      run["end"] = now
      self.ended.append(run)
      self.run = None

    # settled by the driver's foot or by the time to wait. The next activation does not settle it: the brake may still come
    for run in self.ended:
      run["gas"], run["brake"] = now if gas else None, now if brake else None
    settled = [run for run in self.ended if gas or brake or now - run["end"] > OUTCOME_BRAKE_S]
    if settled:
      self.ended = [run for run in self.ended if run not in settled]
      self._write(settled)

  @staticmethod
  def _line(run):
    after = lambda t: None if t is None else round(t - run["end"], 1)
    gas, brake = after(run["gas"]), after(run["brake"])
    return json.dumps({"t": round(run["t"], 1), "level": run["level"], "dur": round(run["end"] - run["t"], 2), "kph0": round(run["v"] * 3.6, 1),
                       "kph1": round(run["v1"] * 3.6, 1), "p": round(run["p"], 2), "r": round(run["r"], 2), "s": round(run["s"], 2),
                       "ped0": round(run["ped0"], 3), "ped_min": round(run["ped"], 3), "lead": run["lead"],
                       "gas_after": gas, "brake_after": brake,
                       "end": "gas" if gas is not None and gas <= OUTCOME_GAS_S else "brake" if brake is not None else "none"},
                      separators=(',', ':'))

  def _write(self, runs):
    if not self.log_enabled:
      return
    lines = "".join(self._line(run) + "\n" for run in runs)

    def write():
      try:
        os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
        if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
          os.replace(LOG_PATH, LOG_PATH + ".1")
        with open(LOG_PATH, 'a') as f:
          f.write(lines)
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()
