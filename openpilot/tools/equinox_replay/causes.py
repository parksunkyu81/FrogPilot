"""Why the car's code cannot take a problem away: four reasons, each with something else to do about it.

  force   the steering force was at its maximum, and the car still turned less than planned
  slow    the car slowed for a navigation turn as it is set to, and the driver wanted to go faster
  driver  the driver went another way than the plan, or closer to the car ahead than the chosen gap
  other   the navigation, the road or a wrong value in the log

tell() reads the reason out of the log, for every moment events.py finds. Only where the values leave no doubt: without a reason a moment
stays a problem. The limits were set beside what the AI had said of 156 scenes by 2026-12-27 (76 no fault of the code, 80 unknown or fixed).
What the AI says of a moment itself goes before this (cases.py). After a change here, raise VERSION in score.py and in rerun.py.
"""
import re

import numpy as np

from ingest import DT

#       id: (name, what it is, what can be done instead)
WHY = {
  "force": ("조향 힘 한계", "조향 힘이 이미 최대인데도 계획만큼 돌지 못했습니다.", "조향을 더 고쳐도 줄지 않습니다. 회전 전에 속도를 더 낮추거나 운전자에게 미리 알리는 쪽으로 줄여야 합니다."),
  "slow": ("회전 감속 중 가스", "회전하려고 설정대로 줄이는 중에 운전자가 더 빨리 가려고 가스를 밟았습니다.", "자주 나오면 회전 목표 속도나 감속 설정이 취향과 맞지 않는 것입니다. 'ATC 회전' 탭에서 설정을 바꿔 계산해 볼 수 있습니다."),
  "driver": ("운전자의 뜻", "추월, 비켜 가기, 안내와 다른 길처럼 운전자가 계획과 다르게 가려고 했습니다.", "문제가 아니므로 할 일이 없습니다."),
  "other": ("내비·노면·기록", "내비 안내, 노면, 잘못 기록된 값이 원인입니다.", "차 코드가 아니라 내비 안내나 문제를 찾는 기준에서 볼 일입니다."),
}

FORCE = ("track", "help")                          # the problems the force can be the reason of
FULL = .98                                         # of the steering torque, 1 is all the car may give
FULL_BEFORE, FULL_SHARE = .5, .8                   # [s] at the maximum already when the car leaves the plan, and this share of the time it is off
FULL_HELP = .7                                     # [s] at the maximum in the turn, right before the driver's hand
STEER_MIN = 10. / 3.6                              # [m/s] the EPS takes no steering below it
PLAN_BEFORE, PLAN_MEAN = .2, .28                   # [m/s²] sideways: the plan went (nearly) straight on before and while the driver steered
LANE_M, LANE_PROB = .25, .5                        # [m] off the middle of a seen lane: the driver may only have put the car back
GAP_S, GAP_M = 1.45, 6.                            # the gap the car keeps at Standard: [s] and [m] when stopped
SLOWER = 1. / 3.6                                  # [m/s] the car ahead is slower by this
TURN_M, TURN_KPH, TURN_S = 350., 10., 120.         # the slowing for a turn: [m] before the point, target at least, the car then turned within [s] (a traffic light)


def _n(seconds):
  return int(round(seconds / DT))


def tell(d, e, turns):
  """(id of WHY, what the log shows) of a moment events.detect() found, or None."""
  p, q = np.searchsorted(d.t, e["from"]), np.searchsorted(d.t, e["to"]) + 1
  f = {"track": _track, "help": _help, "steer": _steer, "gas": _gas}.get(e["kind"])
  return f(d, e, p, max(q, p + 1), turns) if f else None


def _full(d, way):
  """At the maximum towards this side. way: 1 right, -1 left; the torque is positive to the left."""
  return -d["tq"] * way >= FULL


def _track(d, e, p, q, _):
  full = _full(d, -e["side"])                      # the car is on this side of the plan: the torque pulls to the other
  a = p
  while a > 0 and full[a - 1]:
    a -= 1
  if (p - a) * DT >= FULL_BEFORE and full[p:q].mean() >= FULL_SHARE:
    return "force", f"조향 힘이 {(p - a) * DT:.1f}초 전부터 이미 최대"
  return None


def _help(d, e, p, q, _):
  hand = np.flatnonzero((d["pressed"][p:q] > 0) & (d["v"][p:q] > STEER_MIN))
  if not len(hand):
    return None
  end = p + hand[0]
  sec = _full(d, e["side"])[max(p, end - _n(3.)):end].sum() * DT
  return ("force", f"운전자가 잡기 전 {sec:.1f}초 동안 조향 힘이 최대") if sec >= FULL_HELP else None


def _steer(d, e, p, q, _):
  before, force = slice(max(0, p - _n(1.)), p), d["v"] ** 2
  plan = d["dc"] * force
  if before.stop - before.start < _n(.5) or (d["lat"][max(0, p - _n(3.)):p] <= 0).any():
    return None
  if abs(plan[before].mean()) > PLAN_BEFORE or abs(plan[p:q].mean()) > PLAN_MEAN:
    return None
  middle = float(((d["ly1"] + d["ly2"]) / 2)[before].mean())          # > 0: the middle of the lane is right of the car
  if np.minimum(d["lp1"], d["lp2"])[before].mean() >= LANE_PROB and middle * e["side"] > LANE_M:
    return None
  return "driver", f"계획은 거의 직진인데 운전자가 {'오른쪽' if e['side'] > 0 else '왼쪽'}으로 돌림"


def _gas(d, e, p, q, turns):
  v, lead = d["v"][p], d["lead"][p] > 0
  if lead and d["lead_d"][p] <= v * GAP_S + GAP_M and d["lead_v"][p] - v <= -SLOWER:
    return "driver", f"앞차가 {d['lead_d'][p]:.0f}m 앞에서 {(v - d['lead_v'][p]) * 3.6:.0f}km/h 더 느린데 운전자가 밟음"
  cap, kph = float(d["cap"][p]), v * 3.6
  if not 0. < cap < min(kph - .5, d["v_set"][p] - 3.) or d["atc_target"][p] < TURN_KPH or d["info"][p] not in (1, 2) or not 0. < d["dist"][p] <= TURN_M:
    return None
  t, side = d.t[p], "left" if d["info"][p] == 1 else "right"
  if any(x["side"] == side and x["end"] > t and x["t"] < t + TURN_S for x in turns):
    return "slow", f"회전 {d['dist'][p]:.0f}m 앞, 상한 {cap:.0f}km/h보다 빠른 {kph:.0f}km/h에서 운전자가 밟음"
  after = slice(p, min(len(d.t), p + _n(TURN_S)))
  if (d.dist[after] - d.dist[p]).max() > d["dist"][p] + 60.:
    return "driver", "안내한 회전 지점에서 돌지 않고 지나감"
  return None


def of_words(kind, why):
  """The reason behind what the AI wrote before it had to name one of the four."""
  if re.search(r"힘이.*최대|최대.*힘", why):
    return "force"
  if re.search(r"내비|잘못 (찍|기록)|노면|방지턱", why):
    return "other"
  if kind == "gas" and re.search(r"회전 (목표|감속|앞에서|중)|좌회전 감속|우회전 감속|상한", why) and not re.search(r"앞차와|지나감", why):
    return "slow"
  return "driver"
