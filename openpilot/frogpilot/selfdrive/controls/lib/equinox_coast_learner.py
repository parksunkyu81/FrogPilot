"""Equinox custom: the 0.8.14 coast deceleration learner (follow_learner.py, the coast half).

How hard this car slows with the comma pedal at zero and no brake, per speed bin, learned while
openpilot drives the pedal. 0.8.14 used it for its "자동" (auto) slowdown slopes:
  - AutoTurnControl: 0.55 (0.8.14: 0.85) x the 30-60 km/h average, clipped to 0.15-0.35 m/s^2
    (equinox_auto_turn_control.auto_decel_rate, read by equinox_nda);
  - speed cameras: 0.6 x the same average, clipped to 0.17-0.20 m/s^2 (equinox_speed_limiter).

Ported as is: the bins, the sample rule (openpilot engaged, no gas, no brake, pedal command at
zero for COAST_SETTLE_S, at least 10 km/h, lateral accel under 1 m/s^2), the running mean
(alpha = max(1/n, 0.005)), the clip, the trust threshold (40 samples) and the default curve for
untrusted bins. Saved once a minute while it changes, in 0.8.14's CommaFollowLearn format
({"v": 2, "coast": [[mean, samples], ...]}), to the EquinoxCoastLearn param.

What differs (each marked "FrogPilot:"):
  - the road grade is taken out of every sample (2026-12-23). The pedal sits at zero mostly downhill, so the
    raw mean learned the hills instead of the car: 0.16-0.18 m/s^2 at 50-70 km/h on the 12-23 drive, where
    the car coasts at 0.41-0.43 on the level. The turn slope made from it moved between 0.18 and 0.35 from
    one drive to the next. Three days (12-21, 22, 23) now give 0.47, 0.49, 0.45 over 30-60 km/h, raw 0.34,
    0.26, 0.25. "v" is 2 for these means: a saved v 1 state is dropped and learned again;
  - it runs in the planner process at 20 Hz (0.8.14: controlsd at 20 Hz); the pedal command is
    carOutput.actuatorsOutput.gas, the comma pedal command card sent (0.8.14 last_actuators.gas);
  - the lateral accel is v^2 x controlsState.curvature (0.8.14 yawRate x v, but carState.yawRate
    reads 0 for whole segments on this car, so corners would have been learned as coasting);
  - the gap scale and lift margin halves are not here: the gap scale is equinox_follow_gap.py,
    the lift margin belonged to 0.8.14's predictive coasting, which is not ported;
  - the log is /data/log/equinox/coast_learn.jsonl.
"""
import json
import math
import os
import threading

import numpy as np

COAST_BINS_KPH = (10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130)
DEFAULT_COAST_BP_KPH = (0.0, 20.0, 60.0, 100.0, 130.0)
DEFAULT_COAST_MS2 = (0.30, 0.35, 0.50, 0.70, 0.80)
COAST_MIN_KPH = 10.0
COAST_SETTLE_S = 1.0          # pedal fall and engine braking take a moment
COAST_PEDAL_ZERO = 0.01
COAST_LAT_MAX = 1.0
COAST_ALPHA_MIN = 0.005       # long-run average over ~10 s of samples at 20 Hz
COAST_TRUST_SAMPLES = 40
COAST_CLIP = (0.05, 1.5)

PARAM_KEY = "EquinoxCoastLearn"
STATE_VERSION = 2             # 1: means with the road grade still in them
GRAVITY = 9.81
SAVE_INTERVAL_S = 60.0
LOG_INTERVAL_S = 300.0
LOG_PATH = os.getenv("EQUINOX_COAST_LOG_PATH", os.path.join(os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox"), "coast_learn.jsonl"))
LOG_MAX_BYTES = 2 * 1024 * 1024


def _clip(x, lo, hi):
  return min(max(x, lo), hi)


def default_coast_curve():
  """follow_accel_cap.default_coast_curve: the guess for bins with too few samples."""
  return [float(np.interp(b, DEFAULT_COAST_BP_KPH, DEFAULT_COAST_MS2)) for b in COAST_BINS_KPH]


def read_coast_curve(raw):
  """follow_accel_cap.read_follow_learn, the curve: per COAST_BINS_KPH, learned where trusted,
  else the default curve. raw is a saved EquinoxCoastLearn value (str / bytes / None)."""
  curve = default_coast_curve()
  try:
    if isinstance(raw, bytes):
      raw = raw.decode('utf8')
    state = json.loads(raw)
    coast = state.get('coast', []) if state.get('v') == STATE_VERSION else []
    if len(coast) == len(COAST_BINS_KPH):
      curve = [float(m) if int(n) >= COAST_TRUST_SAMPLES and math.isfinite(float(m)) else c
               for (m, n), c in zip(coast, curve)]
  except Exception:
    pass
  return curve


class EquinoxCoastLearner:
  def __init__(self, stats=None, put_fn=None, log=True):
    self.put_fn = put_fn
    self.log_enabled = log
    self.coast = [[0.0, 0] for _ in COAST_BINS_KPH]   # [mean decel, samples]
    self._coast_curve = None
    self._load(stats)
    self._coast_hold = 0.0
    self._dirty = False
    self._json = None
    self._last_save_t = None
    self._last_log_t = None

  # ---- persistence ----
  def _load(self, stats):
    if not stats:
      return False
    try:
      if isinstance(stats, bytes):
        stats = stats.decode('utf8')
      state = json.loads(stats)
      if state.get('v') != STATE_VERSION:
        return False
      coast = state.get('coast', [])
      if len(coast) == len(COAST_BINS_KPH):
        self.coast = [[float(_clip(float(m), *COAST_CLIP)), int(n)] for m, n in coast]
      return True
    except Exception:
      self.coast = [[0.0, 0] for _ in COAST_BINS_KPH]
      return False

  def to_json(self):
    """The saved form; rebuilt only after a bin changed."""
    if self._json is None:
      self._json = json.dumps({'v': STATE_VERSION, 'coast': [[round(m, 3), n] for m, n in self.coast]}, separators=(',', ':'))
    return self._json

  # ---- coast table ----
  def coast_decel(self, v_ego):
    """Coast deceleration (positive m/s^2) at this speed: learned bins with enough samples,
    the default curve elsewhere."""
    if self._coast_curve is None:
      self._coast_curve = [
        m if n >= COAST_TRUST_SAMPLES else float(np.interp(b, DEFAULT_COAST_BP_KPH, DEFAULT_COAST_MS2))
        for b, (m, n) in zip(COAST_BINS_KPH, self.coast)]
    return float(np.interp(max(0.0, float(v_ego)) * 3.6, COAST_BINS_KPH, self._coast_curve))

  def update(self, now, dt, v_ego, a_ego, pedal_cmd, gas, brake, long_active, lat_accel, pitch):
    """follow_learner._update_coast, once per planner frame. pitch: the road grade [rad], uphill positive."""
    v_ego = max(0.0, float(v_ego))
    coasting = (bool(long_active) and not gas and not brake and float(pedal_cmd) <= COAST_PEDAL_ZERO and
                v_ego * 3.6 >= COAST_MIN_KPH and abs(float(lat_accel)) < COAST_LAT_MAX)
    self._coast_hold = self._coast_hold + dt if coasting else 0.0
    if self._coast_hold >= COAST_SETTLE_S and math.isfinite(float(a_ego)) and math.isfinite(float(pitch)):
      kph = v_ego * 3.6
      i = min(range(len(COAST_BINS_KPH)), key=lambda j: abs(COAST_BINS_KPH[j] - kph))
      m, n = self.coast[i]
      sample = float(_clip(-float(a_ego) - GRAVITY * math.sin(float(pitch)), *COAST_CLIP))   # on the level
      n += 1
      alpha = max(1.0 / n, COAST_ALPHA_MIN)
      self.coast[i] = [m + alpha * (sample - m), n]
      self._coast_curve = None
      self._json = None
      self._dirty = True
    self._maybe_persist(now)

  def _maybe_persist(self, now):
    if self._last_save_t is None:
      self._last_save_t = now
      self._last_log_t = now
      return
    if self._dirty and now - self._last_save_t >= SAVE_INTERVAL_S:
      self._last_save_t = now
      self._dirty = False
      if self.put_fn is not None:
        self.put_fn(PARAM_KEY, self.to_json())
    if self.log_enabled and now - self._last_log_t >= LOG_INTERVAL_S:
      self._last_log_t = now
      self._log(now)

  def _log(self, now):
    line = json.dumps({
      't': round(now, 1),
      'coast_kph_decel_n': [[b, round(m, 2), n] for b, (m, n) in zip(COAST_BINS_KPH, self.coast) if n],
    }, separators=(',', ':'))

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
