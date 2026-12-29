"""What counts as a problem of a drive: every rule with its limits, and the moments that break it. The window, the text for the AI and
the README show these rules as they are here.

The score (score.py) compares a drive with the owner's usual driving and hands every lost point to some moment: a good drive has such
moments, too. A problem is something else: a measured value passed a fixed limit while the car's code was the one in charge.
The result is kept with the score: after a change here, raise VERSION in score.py.
"""
import numpy as np

import causes
from ingest import DT

GPS_S = 3.                                         # [s] a position this fresh is the place of the moment
FAULT_MOVING = 2.              # [m/s]
FAULT_START = 10. / 3.6 + .3   # [m/s] the EPS reports a fault from the ignition until the car first does about 10 km/h: normal
FAULT_JOIN, FAULT_LONG = 15., 5.                   # [s]
FAULT_SHOWN = 10.                                  # [s] a fault can last to the end of the drive: its start is what there is to see
HARD_A, HARD_WORSE = -3., -4.                      # [m/s²]
CLOSE_GAP, CLOSE_WORSE, CLOSE_S = .8, .6, 1.5      # [s] behind the car ahead; the shortest gap the owner can choose is 1.0
CLOSE_EASE = .5                                    # [s] more when the limits are eased to nothing
JERK_DA, JERK_WORSE = 1.2, 1.8                     # [m/s²] change of the acceleration in 1 s
JERK_CMD = .2                                      # [m/s²] the command moved the same way: a bump in the road leaves it as it is
TRACK_ERR, TRACK_WORSE, TRACK_S = .4, .8, .3       # [m/s²] sideways, [s]
TRACK_LAG = (.1, .6)                               # [s] the car may follow any plan of this time ago
CENTER_M, CENTER_WORSE, CENTER_S = .4, .6, 1.5     # [m], [s]
LANE_W, LANE_STEADY, LANE_S = (2.4, 3.8), .25, 2.  # [m] a normal lane, its width steady, [s] for this long: not right after a crossing or where it widens
SHAKE_A, SHAKE_WORSE = .15, .3                     # [m/s²] sideways, from the middle of the swing
SHAKE_SWINGS, SHAKE_GAP = 4, 1.5                   # swings in turn to the other side, [s] from one to the next at most
STEER_S, STEER_DEV, STEER_WORSE = .5, .4, .8       # [s], [m/s²] sideways off the plan
GAS_S, GAS_MORE, GAS_WORSE = 1., .5, 1.5           # [s], [m/s²] more than the car gave by itself
GAS_SET = 3.                                       # [km/h] this close to the set speed the driver only wants to go faster than that
BRAKE_CMD, BRAKE_A, BRAKE_WORSE = .2, -.7, -1.5    # [m/s²] the car still wanted to speed up; the driver really braked
HELP_AUTO, HELP_WORSE = .8, .5                     # share of the turn the car made by itself
STEER_MIN = causes.STEER_MIN
MARK_BEFORE, MARK_AFTER, MARK_JOIN = 12., 1., 5.   # [s] what the driver found odd was before the tap; taps this close are one
SANE_C = .25                                       # [1/m] a turn of 4 m: this car's tightest is 5.7 m, more is a wrong value (-3.22 at the start of 00000032)

RULES = {
  "mark":  f"운전자가 이상하다고 느껴 화면의 RPM 칸(또는 사이드바의 깃발)을 누름. 누르기 {MARK_BEFORE:.0f}초 전부터 봄. 무엇이 이상했는지는 기록에 없음",
  "fault": f"달리는 중 조향 장치(EPS)가 오류를 알림. 시동 뒤 처음 10km/h까지 나오는 정상 신호는 빼고, {FAULT_JOIN:.0f}초 안에 이어진 것은 1번",
  "hard":  f"크루즈가 켜져 있었거나 막 꺼진 때(3초 안) 감속이 {HARD_A:.0f}m/s²를 넘음",
  "close": f"크루즈가 켜진 채 앞차와의 시간 간격이 {CLOSE_GAP}초 미만으로 {CLOSE_S}초 넘게 이어짐",
  "jerk":  f"1초 사이 가속도가 {JERK_DA}m/s² 넘게 변했고, 차의 가속 명령도 같은 쪽으로 {JERK_CMD}m/s² 넘게 변함. 명령이 그대로인 노면 충격과 운전자 페달은 뺌",
  "track": f"손을 뗀 상태에서 실제 길이 계획(0.1~0.6초 전)과 옆 가속도로 {TRACK_ERR}m/s² 넘게 다른 것이 {TRACK_S}초 넘게 이어짐",
  "center": f"곧은 길에서 손을 뗀 채 차로 가운데에서 {CENTER_M * 100:.0f}cm 넘게 {CENTER_S}초 넘게 벗어남. 차선 두 개가 {LANE_S:.0f}초 넘게 보이고 폭이 일정할 때만 봄. 깜빡이와 차선변경 앞뒤는 뺌",
  "shake": f"손을 뗀 상태에서 옆 가속도가 {SHAKE_A}m/s² 넘게 좌우로 번갈아 {SHAKE_SWINGS}번 이상 흔들림. 한 번 도는 것은 흔들림이 아님",
  "steer": f"깜빡이 없이 핸들을 {STEER_S}초 넘게 잡아 계획과 옆 가속도로 {STEER_DEV}m/s² 넘게 다르게 돌림. 가볍게 잡은 것과 내비 회전은 뺌",
  "gas":   f"크루즈가 켜진 채 가스를 {GAS_S:.0f}초 넘게 밟아 차가 내던 것보다 {GAS_MORE}m/s² 넘게 더 가속함. 출발, 브레이크에서 바로 옮겨 밟은 것, 설정 속도에 다 온 때는 뺌",
  "brake": f"차가 계속 가속하려 할 때({BRAKE_CMD}m/s² 넘는 명령) 운전자가 {-BRAKE_A}m/s² 넘게 브레이크를 밟음. 이 차는 브레이크를 스스로 못 밟으므로 그 밖의 브레이크는 문제가 아님",
  "help":  f"깜빡이를 켠 내비 회전에서 차가 스스로 돈 몫이 {HELP_AUTO * 100:.0f}% 미만. 조향이 안 되는 10km/h 미만 부분은 뺌",
}


def runs(b):
  d = np.diff(np.r_[0, b.astype(np.int8), 0])
  return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1), strict=True))


def _n(seconds):
  return max(1, int(round(seconds / DT)))


def around(b, seconds):
  """b, and this long before and after it."""
  c = np.r_[0, np.cumsum(b.astype(np.int64))]
  i, k = np.arange(len(b)), _n(seconds)
  return c[np.minimum(i + k + 1, len(b))] > c[np.maximum(i - k, 0)]


def joined(b, seconds):
  """Runs of b with the holes shorter than this closed."""
  out = []
  for p, q in runs(b):
    if out and p - out[-1][1] <= _n(seconds):
      out[-1][1] = q
    else:
      out.append([p, q])
  return out


def lately(b, seconds):
  """b now or at any time this long before."""
  c = np.r_[0, np.cumsum(b.astype(np.int64))]
  i = np.arange(len(b))
  return c[i + 1] > c[np.maximum(i - _n(seconds), 0)]


def mean(x, seconds):
  """Centred moving average that stays right at both ends."""
  c = np.r_[0., np.cumsum(x, dtype=np.float64)]
  i, k = np.arange(len(x)), _n(seconds) // 2
  lo, hi = np.maximum(i - k, 0), np.minimum(i + k + 1, len(x))
  return (c[hi] - c[lo]) / (hi - lo)


def faults(d):
  """[(first, end)] of the steering faults on the move, those close together as one."""
  v, bad = d["v"], d["fault"] > 0
  kept = np.zeros(len(v), bool)
  driven = np.maximum.accumulate(v) if len(v) else v
  for p, q in runs(bad):
    if driven[p] >= FAULT_START and v[p:q].max() > FAULT_MOVING:
      kept[p:q] = True
  return joined(kept, FAULT_JOIN)


def _side(x):
  return "오른쪽" if x > 0 else "왼쪽"


def detect(d, turns, ease=1.):
  """Every problem of a drive but the ATC verdicts (judge.py): [{kind, t, from, to, level, text, cause}], level 2 = clearly past the limit.
  cause: [id, words] of causes.py where the log shows that the car's code cannot help it, else None.
  from, to: where the fault itself begins and ends. That is what the window plays.
  ease < 1: also what stays below the limits, down to this share of them. That is no problem, but it may be what the driver felt (why.py)."""
  close_gap = CLOSE_GAP + (1. - ease) * CLOSE_EASE
  t, v, n = d.t, d["v"], len(d.t)
  a, cmd, c, dc = mean(d["a"], .3), d["accel_cmd"], d["c"], d["dc"]
  lat, long, pressed, brake, gas = (d[k] > 0 for k in ("lat", "long", "pressed", "brake", "gas"))
  clean, blinker = ~around(d.gap | (np.abs(c) > SANE_C), 1.), (d["lb"] > 0) | (d["rb"] > 0)
  kph = lambda i: f"{v[i] * 3.6:.0f}km/h"
  out = []

  def add(kind, i, span, worse, text, way=0, side=0):
    """kph, turn and way (jerk: up or down) tell which moments are alike (cases.py). side: 1 right, -1 left, for causes.py."""
    out.append({"kind": kind, "t": round(float(t[i]), 2), "from": round(float(t[max(span[0], 0)]), 2), "to": round(float(t[min(span[1], n) - 1]), 2),
                "level": 2 if worse else 1, "text": text, "kph": round(float(v[i] * 3.6), 1), "turn": bool(in_turn[i]), "way": way, "side": int(side)})

  in_turn = np.zeros(n, bool)
  for q in turns:
    in_turn[np.searchsorted(t, q["t"] - 3.):np.searchsorted(t, q["end"] + 2.)] = True
  where = lambda i: "회전 중 " if in_turn[i] else ""

  # *** the driver's word ***
  last = -MARK_JOIN
  for m in (x[0] for x in d.texts if x[1] == "mark"):
    if m - last >= MARK_JOIN and t[0] <= m:
      i = min(int(np.searchsorted(t, m)), n - 1)
      lead = f", 앞차 {d['lead_d'][i]:.0f}m" if d["lead"][i] > 0 else ""
      add("mark", i, (i - _n(MARK_BEFORE), i + _n(MARK_AFTER)), False, f"{where(i)}{kph(i)}, 크루즈 {'켜짐' if long[i] else '꺼짐'}, 조향 {'켜짐' if lat[i] else '꺼짐'}{lead}")
      out[-1]["kph"] = None                        # two taps at one speed need not be about the same thing (cases.alike)
    last = m

  # *** safety ***
  for p, q in faults(d):
    sec = (q - p) * DT
    add("fault", p, (p, min(q, p + _n(FAULT_SHOWN))), sec > FAULT_LONG, f"{sec:.0f}초 동안, {kph(p)}, 조향 {'켜짐' if lat[max(0, p - _n(.2)):p + 1].any() else '꺼짐'}")
  was_long = around(long, 3.)
  for p, q in joined((a < HARD_A * ease) & clean & was_long, 2.):
    i = p + int(np.argmin(a[p:q]))
    if long[max(0, p - _n(3.)):p + 1].any():
      add("hard", p, (p, q), a[i] < HARD_WORSE, f"{a[i]:.1f}m/s², {kph(p)}, {'운전자 브레이크' if brake[p:q].any() else '브레이크 없이'}")
  gap = np.where(d["lead"] > 0, d["lead_d"] / np.maximum(v, .1), 99.)
  for p, q in joined((gap < close_gap) & (v > 5.) & long & clean, .5):
    if (q - p) * DT > CLOSE_S:
      i = p + int(np.argmin(gap[p:q]))
      add("close", i, (p, q), gap[i] < CLOSE_WORSE, f"{gap[i]:.1f}초 간격({d['lead_d'][i]:.0f}m), {(q - p) * DT:.1f}초 동안, {kph(i)}")

  # *** speed ***
  alone = long & ~around(gas | brake, 1.) & (v > 1.5) & clean
  h = _n(.5)
  da, dcmd = np.zeros(n), np.zeros(n)
  if n > 6 * h:
    da[h:-h] = a[2 * h:] - a[:-2 * h]
    # the car answers 0.3-0.7 s after the command: how far that moved, the same way, up to a second before
    dcmd[3 * h:-h] = np.max([(cmd[3 * h - k:n - h - k] - cmd[h - k:n - 3 * h - k]) * np.sign(da[3 * h:-h]) for k in (0, h // 2, h)], axis=0)
  for p, q in joined((np.abs(da) > JERK_DA * ease) & (dcmd > JERK_CMD * ease) & alone, 2.):
    i = p + int(np.argmax(np.abs(da[p:q]) * alone[p:q]))
    add("jerk", i, (p - h, q + h), abs(da[i]) > JERK_WORSE, f"1초에 가속도 {da[i]:+.1f}m/s² (명령 {np.sign(da[i]) * dcmd[i]:+.2f}), {kph(i)}", way=int(np.sign(da[i])))
  for p, q in joined(gas, .5):
    b = max(0, p - _n(1.))
    if p - b < _n(.5) or long[b:p].mean() < .8 or brake[b:p].any() or v[p] <= 2. or not clean[p:q].all() or gas[p:q].sum() * DT <= GAS_S:
      continue
    if d["v_set"][p] > 0. and v[p] * 3.6 > d["v_set"][p] - GAS_SET:
      continue
    before, more = float(a[b:p].mean()), float(a[p:q].max())
    if more - before > GAS_MORE * ease:
      lead = f", 앞차 {d['lead_d'][p]:.0f}m" if d["lead"][p] > 0 else ", 앞차 없음"
      add("gas", p, (p, q), more - before > GAS_WORSE, f"{(q - p) * DT:.1f}초 밟음, 가속도 {before:+.1f} → {more:+.1f}m/s² (명령 {cmd[b:p].mean():+.2f}), {kph(p)}{lead}")
  for p, q in joined(brake, .5):
    b = max(0, p - _n(1.))
    if p - b < _n(.5) or long[b:p].mean() < .8 or v[p] <= 2. or not clean[p:q].all() or gas[b:p].any():
      continue
    asked, low = float(cmd[b:p].mean()), float(a[p:min(q, p + _n(4.)) + 1].min())
    if asked > BRAKE_CMD and low < BRAKE_A * ease:
      lead = f", 앞차 {d['lead_d'][p]:.0f}m" if d["lead"][p] > 0 else ", 앞차 없음"
      add("brake", p, (p, min(q, p + _n(4.)) + 1), low < BRAKE_WORSE, f"가속 명령 {asked:+.2f}m/s²인데 브레이크 {low:.1f}m/s², {kph(p)}{lead}")

  # *** steering ***
  hands_off = lat & ~around(pressed, .5) & clean & (v > 4.)
  force = v * v
  delays = [np.interp(t - s, t, dc) for s in np.arange(TRACK_LAG[0], TRACK_LAG[1] + .01, .1)]
  high, low = np.max(delays, axis=0), np.min(delays, axis=0)
  off_plan = mean((np.maximum(c - high, 0.) - np.maximum(low - c, 0.)) * force, .2)     # > 0: the car is right of every recent plan
  over = (np.abs(off_plan) > TRACK_ERR * ease) & hands_off
  for p, q in joined(over, 2.):
    if max(y - x for x, y in runs(over[p:q])) * DT > TRACK_S:
      i = p + int(np.argmax(np.abs(off_plan[p:q]) * over[p:q]))
      add("track", i, (p, q), abs(off_plan[i]) > TRACK_WORSE, f"{where(i)}계획보다 {_side(off_plan[i])}으로 {abs(off_plan[i]):.1f}m/s², {over[p:q].sum() * DT:.1f}초 동안, {kph(i)}", side=np.sign(off_plan[i]))
  straight = hands_off & (np.abs(c) < 1 / 400) & (v > 6.) & ~around(d["lc_state"] != 0, 3.) & ~around(blinker, 3.)
  width = mean(d["ly2"] - d["ly1"], .3)
  lane = (d["lp1"] > .6) & (d["lp2"] > .6) & (width > LANE_W[0]) & (width < LANE_W[1]) & (np.abs(width - mean(width, LANE_S)) < LANE_STEADY)
  straight &= ~lately(~lane, LANE_S)
  middle = mean((d["ly1"] + d["ly2"]) / 2, .5)       # > 0: the middle of the lane is right of the car
  for p, q in joined((np.abs(middle) > CENTER_M * ease) & straight, .5):
    if (q - p) * DT > CENTER_S:
      i = p + int(np.argmax(np.abs(middle[p:q]) * straight[p:q]))
      add("center", i, (p, q), abs(middle[i]) > CENTER_WORSE, f"{_side(-middle[i])}으로 {abs(middle[i]) * 100:.0f}cm, {(q - p) * DT:.1f}초 동안, {kph(i)}")
  sway = c * force
  sway = mean(sway - mean(sway, 2.), .1)
  swings = [(p + int(np.argmax(np.abs(sway[p:q]))), np.sign(sway[p])) for p, q in runs(np.abs(sway) > SHAKE_A * ease) if hands_off[p:q].all() and not in_turn[p:q].any()]
  k = 0
  while k < len(swings):
    e = k
    while e + 1 < len(swings) and swings[e + 1][1] != swings[e][1] and t[swings[e + 1][0]] - t[swings[e][0]] < SHAKE_GAP:
      e += 1
    if e - k + 1 >= SHAKE_SWINGS:
      top = max(abs(sway[i]) for i, _ in swings[k:e + 1])
      first, last = swings[k][0], swings[e][0]
      add("shake", first, (first, last + 1), top > SHAKE_WORSE, f"좌우로 {e - k + 1}번, 가장 클 때 {top:.2f}m/s², {t[last] - t[first]:.1f}초 동안, {kph(first)}")
    k = e + 1
  turned = mean((c - np.interp(t - .3, t, dc)) * force, .3)
  for p, q in joined(pressed & lat, .5):
    if v[p] <= 4. or pressed[p:q].sum() * DT <= STEER_S or blinker[max(0, p - _n(2.)):q].any() or in_turn[p:q].any() or not clean[p:q].all():
      continue
    i = p + int(np.argmax(np.abs(turned[p:q])))
    if abs(turned[i]) > STEER_DEV * ease:
      add("steer", p, (p, q), abs(turned[i]) > STEER_WORSE, f"{(q - p) * DT:.1f}초 잡고 계획보다 {_side(turned[i])}으로 {abs(turned[i]):.1f}m/s², {kph(p)}", side=np.sign(turned[i]))

  # *** turns ***
  for q in turns:
    if not q["scored"]:
      continue
    s = slice(np.searchsorted(t, q["t"]), np.searchsorted(t, q["end"]) + 1)
    way = np.maximum(c[s] * v[s] * d.dt[s] * (-1 if q["side"] == "left" else 1), 0.)
    able = v[s] > STEER_MIN
    if way[able].sum() < .5 * way.sum() or way.sum() <= 0.:
      continue
    auto = float(way[able & lat[s] & ~pressed[s]].sum() / way[able].sum())
    if auto < HELP_AUTO:
      add("help", s.start, (s.start, s.stop), auto < HELP_WORSE, f"{'좌회전' if q['side'] == 'left' else '우회전'} {q['angle']}°: 차가 스스로 돈 몫 {auto * 100:.0f}%, {kph(s.start)}로 진입", side=-1 if q["side"] == "left" else 1)
  at = d.gps[np.clip(np.searchsorted(d.gps[:, 0], [e["t"] for e in out]), 0, len(d.gps) - 1)] if len(d.gps) else None
  for k, e in enumerate(out):
    e["cause"] = causes.tell(d, e, turns)
    e["at"] = [round(float(x), 5) for x in at[k, 1:]] if at is not None and abs(at[k, 0] - e["t"]) < GPS_S else None
  return sorted(out, key=lambda e: e["t"])
