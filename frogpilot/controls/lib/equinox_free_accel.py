"""Equinox custom: less acceleration on a free road while the driver is likely to brake soon (part of EquinoxSoftReturn).

2026-12-31, 0000006c: 42 % of the brakes came with nobody within 4 s, about half of them while the plan still sped up by more than 0.3 m/s^2
towards lights and queues that the car ahead's signal does not show yet. Keeping a far car in mind that comes and goes did not tell those
brakes any sooner. How long ago the driver braked did: speeding up within 3 s of a brake ended in the next one 58 % of the time, after a minute 15 %.

p = chance of a brake within 4 s on a free road: the 29 inputs of equinox_engine_brake.py and four of the driver's own pedals (HISTORY),
logistic, equinox_free_accel_model.json. From P_START on the ceiling of the planner's acceleration goes from CAP_ACCEL down to 0 at P_START + P_WIDTH.
It comes down by FALL and goes back up by RISE a second, so it does not jump as p does.

It only takes away acceleration. The ceiling never goes under 0 here: on a free road the car is not slowed (owner, 2026-12-30). A steady speed
stays as it is, so a brake out of a steady speed is not helped. Cars ahead, corners and cameras stay with the planner.
In experimental mode the planner does not use this ceiling and nothing changes.

Replay and numbers: tuning-log.md 2027-01-01, docs/equinox/soft_return_design.md.
"""
import json
import math
import os

import numpy as np

from openpilot.frogpilot.controls.lib.equinox_engine_brake import FREE_GAP_S, INPUTS

MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "equinox_free_accel_model.json")

HISTORY = ('brake_5s', 'brake_20s', 'gas_5s', 'brake_share_60s')
MIN_SPEED_MS = 30. / 3.6
P_START = 0.30
P_WIDTH = 0.20
P_END = 0.22              # once it works it goes on down to this
P_FILTER_S = 0.3
CAP_ACCEL = 0.8           # m/s^2, the ceiling at P_START
FALL = 1.0                # m/s^2 per second
RISE = 0.2
AGO_MAX_S = 60.           # a pedal pressed longer ago counts as this long
STATE = 3                 # frogpilotPlan.equinoxSoftReturn
EASED_S = 4.              # a gas press this long after it answers this ceiling, not the pedal level or the gap


class FreeBrakeModel:
  def __init__(self, path=MODEL_PATH):
    with open(path) as f:
      m = json.load(f)
    if tuple(m["inputs"]) != INPUTS + HISTORY:
      raise ValueError("equinox_free_accel_model.json does not match the inputs")
    self.mean, self.scale, self.weight = (np.array(m[k], dtype=float) for k in ("mean", "scale", "weight"))
    if not all(x.shape == (len(INPUTS) + len(HISTORY),) and np.all(np.isfinite(x)) for x in (self.mean, self.scale, self.weight)) or \
       np.any(self.scale <= 0.):
      raise ValueError("equinox_free_accel_model.json: bad numbers")
    self.bias = float(m["bias"])

  def predict(self, x):
    z = np.clip((np.asarray(x, dtype=float) - self.mean) / self.scale, -5., 5.)
    return 1. / (1. + math.exp(-min(max(float(z @ self.weight) + self.bias, -50.), 50.)))


class EquinoxFreeAccel:
  def __init__(self, model=None):
    self.model = model or FreeBrakeModel()
    self.brake_ago = self.gas_ago = AGO_MAX_S
    self.brake_share = None
    self.ceiling = None     # m/s^2, None while it does nothing
    self.prob = 0.
    self.last_t = -math.inf

  @property
  def easing(self):
    return self.ceiling is not None

  def eased_recently(self, now):
    return now - self.last_t < EASED_S

  def _remember(self, dt, brake, gas):
    self.brake_ago = 0. if brake else min(self.brake_ago + dt, AGO_MAX_S)
    self.gas_ago = 0. if gas else min(self.gas_ago + dt, AGO_MAX_S)
    self.brake_share = float(brake) if self.brake_share is None else self.brake_share + (float(brake) - self.brake_share) * dt / (AGO_MAX_S + dt)

  def update(self, now, dt, active, v_ego, brake, gas, lead_distance, inputs, a_target, ceiling):
    """Once per planner frame, also with openpilot off: the driver's pedals count then, too.
    active: openpilot has the pedal, with fresh messages. lead_distance: m, 0 without a car ahead.
    inputs: the 29 of equinox_engine_brake.model_inputs, None when not known.
    a_target: the plan now. Returns the ceiling to use, never over the one handed in."""
    self._remember(dt, brake, gas)
    if not active or brake or gas:
      self.ceiling, self.prob = None, 0.
      return ceiling

    free = not 0. < lead_distance <= FREE_GAP_S * v_ego
    prob = 0.
    if free and v_ego > MIN_SPEED_MS and inputs is not None and all(math.isfinite(x) for x in inputs):
      prob = self.model.predict([*inputs, math.exp(-self.brake_ago / 5.), math.exp(-self.brake_ago / 20.), math.exp(-self.gas_ago / 5.),
                                 self.brake_share])
    self.prob += (prob - self.prob) * dt / (P_FILTER_S + dt)
    if self.prob >= (P_START if self.ceiling is None else P_END):
      want = CAP_ACCEL * min(max(1. - (self.prob - P_START) / P_WIDTH, 0.), 1.)
      if self.ceiling is None:
        # from the plan of this moment: one that is already lower has nothing to come down from
        self.ceiling = max(min(a_target, ceiling), want, 0.)
      if want < self.ceiling:
        self.ceiling = max(self.ceiling - FALL * dt, want)
      else:
        self.ceiling = min(self.ceiling + RISE * dt, want)
    elif self.ceiling is not None:
      self.ceiling += RISE * dt
    if self.ceiling is None:
      return ceiling
    if self.ceiling >= ceiling:
      self.ceiling = None
      return ceiling
    if a_target >= self.ceiling - 0.05:   # it really holds the plan down
      self.last_t = now
    return self.ceiling
