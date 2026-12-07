#!/usr/bin/env python3
"""Comma pedal calibration for the Equinox: how much pedal gives how much acceleration.

Reads rlogs and measures the car itself, not the controller: each sample pairs the pedal
command actually sent on CAN (GAS_COMMAND, 0x200) with the acceleration the car showed a
moment later, corrected for road grade. Because it measures the car, logs from the 0.8.14
fork are as good as FrogPilot logs.

Per speed bin it fits   pedal = offset + gain * a_flat
  offset  pedal that holds speed on flat ground (EQUINOX_PEDAL_OFFSET in carcontroller)
  gain    extra pedal per 1 m/s^2 of acceleration
and, from samples with the pedal released and no brake, the coasting deceleration per bin
(input for the coast controller).

Usage (on the device, or anywhere with logs and openpilot):
  python3 selfdrive/debug/equinox_pedal_calib.py                       # every segment in realdata
  python3 selfdrive/debug/equinox_pedal_calib.py /data/media/0/realdata/2026-12-10--08-12-01--3
  python3 selfdrive/debug/equinox_pedal_calib.py <segment dirs or rlog files> --lag 0.5
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

GAS_COMMAND_ADDR = 0x200
G = 9.81
SAMPLE_DT = 0.05  # resample everything to 20 Hz

SPEED_BINS_KPH = [5, 15, 25, 35, 50, 65, 80, 95, 110, 130]
MIN_SAMPLES = 200        # 10 s of usable data per bin
STEADY_WINDOW_S = 0.5    # the pedal must have been steady this long for a sample to count
STEADY_PEDAL_DELTA = 0.03
LAG_CANDIDATES_S = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0]
OUTLIER_SIGMA = 2.5


# ---------------------------------------------------------------- log reading

def decode_gas_command(dat: bytes) -> float | None:
  """Pedal command 0..1 from a GAS_COMMAND frame, 0 when the pedal is not enabled."""
  if len(dat) < 6:
    return None
  enable = bool(dat[4] & 0x80)
  if not enable:
    return 0.0
  raw = (dat[0] << 8) | dat[1]
  value = raw * 0.125677 - 75.909  # GAS_COMMAND scale/offset from the GM community DBC
  return float(np.clip(value / 255., 0., 1.))


def find_rlogs(paths: list[str]) -> list[str]:
  if not paths:
    paths = ["/data/media/0/realdata"]
  found = []
  for p in paths:
    if os.path.isfile(p):
      found.append(p)
      continue
    for root, _, files in os.walk(p):
      for name in ("rlog.zst", "rlog.bz2", "rlog"):
        if name in files:
          found.append(os.path.join(root, name))
          break
  return sorted(found)


def extract(rlog_path: str) -> dict[str, np.ndarray] | None:
  """20 Hz arrays: t, v, a, pitch, pedal, long_active, gas, brake, drive."""
  from openpilot.tools.lib.logreader import LogReader

  pedal_t, pedal_v = [], []
  cs_t, cs_v, cs_a, cs_gas, cs_brake, cs_drive = [], [], [], [], [], []
  cc_t, cc_active, cc_pitch = [], [], []

  try:
    msgs = LogReader(rlog_path, sort_by_time=True)
    for m in msgs:
      w = m.which()
      t = m.logMonoTime * 1e-9
      if w == "sendcan":
        for c in m.sendcan:
          if c.address == GAS_COMMAND_ADDR:
            cmd = decode_gas_command(bytes(c.dat))
            if cmd is not None:
              pedal_t.append(t)
              pedal_v.append(cmd)
      elif w == "carState":
        cs = m.carState
        cs_t.append(t)
        cs_v.append(cs.vEgo)
        cs_a.append(cs.aEgo)
        cs_gas.append(cs.gasPressed)
        cs_brake.append(cs.brakePressed)
        cs_drive.append(str(cs.gearShifter) == "drive")
      elif w == "carControl":
        cc = m.carControl
        cc_t.append(t)
        try:
          active = cc.longActive
        except Exception:
          active = cc.enabled
        cc_active.append(bool(active))
        try:
          o = list(cc.orientationNED)
          cc_pitch.append(o[1] if len(o) == 3 else 0.)
        except Exception:
          cc_pitch.append(0.)
  except Exception as e:
    print(f"  skipped {rlog_path}: {e}", file=sys.stderr)
    return None

  if len(cs_t) < 100 or len(pedal_t) < 10:
    return None

  t = np.arange(cs_t[0], cs_t[-1], SAMPLE_DT)

  def hold(src_t, src_v, default=0.):
    # last value at or before each sample time (zero-order hold)
    if not src_t:
      return np.full(len(t), default)
    idx = np.searchsorted(src_t, t, side="right") - 1
    out = np.asarray(src_v, dtype=float)[np.clip(idx, 0, None)]
    out[idx < 0] = default
    return out

  return {
    "t": t,
    "v": np.interp(t, cs_t, cs_v),
    "a": np.interp(t, cs_t, cs_a),
    "pitch": hold(cc_t, cc_pitch),
    "pedal": hold(pedal_t, pedal_v),
    "long_active": hold(cc_t, cc_active) > 0.5,
    "gas": hold(cs_t, cs_gas) > 0.5,
    "brake": hold(cs_t, cs_brake) > 0.5,
    "drive": hold(cs_t, cs_drive) > 0.5,
  }


def concat(chunks: list[dict[str, np.ndarray]]) -> dict[str, np.ndarray]:
  return {k: np.concatenate([c[k] for c in chunks]) for k in chunks[0]}


# ---------------------------------------------------------------- analysis (pure numpy)

def flat_accel(d: dict[str, np.ndarray]) -> np.ndarray:
  # pitch positive = nose up (uphill), where gravity takes away acceleration
  return d["a"] + G * np.sin(d["pitch"])


def shifted(x: np.ndarray, lag_s: float) -> np.ndarray:
  """x(t + lag): the response a lag later, NaN past the end."""
  n = int(round(lag_s / SAMPLE_DT))
  if n == 0:
    return x.copy()
  out = np.full(len(x), np.nan)
  out[:-n] = x[n:]
  return out


def base_mask(d: dict[str, np.ndarray]) -> np.ndarray:
  return d["long_active"] & d["drive"] & ~d["gas"] & ~d["brake"] & (d["v"] > SPEED_BINS_KPH[0] / 3.6)


def steady_mask(pedal: np.ndarray) -> np.ndarray:
  n = max(1, int(round(STEADY_WINDOW_S / SAMPLE_DT)))
  prev = np.concatenate([np.full(n, np.nan), pedal[:-n]])
  return np.abs(pedal - prev) < STEADY_PEDAL_DELTA


def robust_line(x: np.ndarray, y: np.ndarray) -> tuple[float, float, float, int]:
  """y = offset + gain * x, refit once without outliers. Returns offset, gain, r2, n."""
  keep = np.isfinite(x) & np.isfinite(y)
  for _ in range(2):
    if keep.sum() < 3 or np.ptp(x[keep]) < 1e-3:
      return math.nan, math.nan, math.nan, int(keep.sum())
    gain, offset = np.polyfit(x[keep], y[keep], 1)
    resid = y - (offset + gain * x)
    sigma = np.nanstd(resid[keep])
    keep = keep & (np.abs(resid) < OUTLIER_SIGMA * max(sigma, 1e-6))
  pred = offset + gain * x[keep]
  ss_res = float(np.sum((y[keep] - pred) ** 2))
  ss_tot = float(np.sum((y[keep] - y[keep].mean()) ** 2))
  r2 = 1. - ss_res / ss_tot if ss_tot > 0 else math.nan
  return float(offset), float(gain), r2, int(keep.sum())


def fit_pedal(d: dict[str, np.ndarray], lag_s: float) -> list[dict]:
  a_resp = shifted(flat_accel(d), lag_s)
  mask = base_mask(d) & steady_mask(d["pedal"]) & (d["pedal"] > 0.001) & np.isfinite(a_resp)
  v_kph = d["v"] * 3.6
  rows = []
  for lo, hi in zip(SPEED_BINS_KPH[:-1], SPEED_BINS_KPH[1:], strict=True):
    m = mask & (v_kph >= lo) & (v_kph < hi)
    offset, gain, r2, n = robust_line(a_resp[m], d["pedal"][m]) if m.sum() >= MIN_SAMPLES else (math.nan,) * 3 + (int(m.sum()),)
    rows.append({"lo": lo, "hi": hi, "n": n, "offset": offset, "gain": gain, "r2": r2,
                 "a_lo": float(np.nanpercentile(a_resp[m], 10)) if m.sum() else math.nan,
                 "a_hi": float(np.nanpercentile(a_resp[m], 90)) if m.sum() else math.nan})
  return rows


def best_lag(d: dict[str, np.ndarray]) -> float:
  scores = []
  for lag in LAG_CANDIDATES_S:
    rows = [r for r in fit_pedal(d, lag) if math.isfinite(r["r2"])]
    weight = sum(r["n"] for r in rows)
    scores.append(sum(r["r2"] * r["n"] for r in rows) / weight if weight else -1.)
  return LAG_CANDIDATES_S[int(np.argmax(scores))]


def coast_decel(d: dict[str, np.ndarray]) -> list[dict]:
  """Deceleration with the pedal off and no brake, engaged or not (positive m/s^2)."""
  a = flat_accel(d)
  n = max(1, int(round(1.0 / SAMPLE_DT)))
  off_for_1s = np.convolve((d["pedal"] < 0.001).astype(float), np.ones(n), "full")[:len(a)] >= n
  mask = d["drive"] & ~d["gas"] & ~d["brake"] & off_for_1s
  v_kph = d["v"] * 3.6
  rows = []
  for lo, hi in zip(SPEED_BINS_KPH[:-1], SPEED_BINS_KPH[1:], strict=True):
    m = mask & (v_kph >= lo) & (v_kph < hi)
    rows.append({"lo": lo, "hi": hi, "n": int(m.sum()),
                 "decel": float(-np.median(a[m])) if m.sum() >= MIN_SAMPLES // 2 else math.nan})
  return rows


# ---------------------------------------------------------------- report

def fmt(x: float, nd: int = 3) -> str:
  return f"{x:.{nd}f}" if math.isfinite(x) else "  -  "


def report(d: dict[str, np.ndarray], lag: float) -> None:
  engaged_min = (base_mask(d) & (d["pedal"] > 0.001)).sum() * SAMPLE_DT / 60
  print(f"\nsamples: {len(d['t']) * SAMPLE_DT / 60:.1f} min of driving, {engaged_min:.1f} min engaged with the pedal on")
  print(f"pedal -> acceleration lag used: {lag:.1f} s\n")

  rows = fit_pedal(d, lag)
  print("speed km/h    n    offset   gain    R2     accel range (10-90%)")
  for r in rows:
    print(f"{r['lo']:4d}-{r['hi']:<4d} {r['n']:6d}   {fmt(r['offset'])}   {fmt(r['gain'])}  {fmt(r['r2'], 2)}   "
          f"{fmt(r['a_lo'], 2)} .. {fmt(r['a_hi'], 2)}")

  coast = coast_decel(d)
  print("\ncoast (pedal off, no brake)")
  print("speed km/h    n    decel m/s^2")
  for r in coast:
    print(f"{r['lo']:4d}-{r['hi']:<4d} {r['n']:6d}   {fmt(r['decel'], 2)}")

  good = [r for r in rows if math.isfinite(r["offset"]) and r["r2"] > 0.3]
  if good:
    bp = [round((r["lo"] + r["hi"]) / 2 / 3.6, 1) for r in good]
    print("\n# fitted, for opendbc gm/carcontroller.py (review before use; bins with R2 <= 0.3 left out)")
    print(f"EQUINOX_PEDAL_OFFSET_BP = {bp}  # m/s")
    print(f"EQUINOX_PEDAL_OFFSET_V = {[round(r['offset'], 3) for r in good]}")
    print(f"EQUINOX_PEDAL_GAIN_V = {[round(r['gain'], 3) for r in good]}  # pedal per m/s^2")
  else:
    print("\nnot enough steady engaged data for a fit yet (need about 10 s per speed bin)")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("paths", nargs="*", help="segment dirs, route dirs or rlog files (default: /data/media/0/realdata)")
  parser.add_argument("--lag", type=float, default=None, help="pedal -> acceleration lag in s (default: pick the best fit)")
  args = parser.parse_args()

  rlogs = find_rlogs(args.paths)
  if not rlogs:
    sys.exit("no rlogs found")
  print(f"reading {len(rlogs)} rlog(s)")
  chunks = []
  for p in rlogs:
    c = extract(p)
    if c is not None:
      chunks.append(c)
      print(f"  {p}: {len(c['t']) * SAMPLE_DT:.0f} s")
  if not chunks:
    sys.exit("no usable segments (need carState, carControl and pedal commands on sendcan)")

  d = concat(chunks)
  lag = args.lag if args.lag is not None else best_lag(d)
  report(d, lag)


if __name__ == "__main__":
  main()
