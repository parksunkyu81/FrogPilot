"""Why did this scene feel wrong, and what can be done about it? For the panel beside the video.

  look()   at once, from the log alone: what changed in the seconds before, and everything in them that is past a limit of events.py, or
           close to one, or a state of the car a driver may not expect. These are candidates: what the owner felt is not in the log.
  Ask      the AI reads the log and the code and names the cause and the solution. It changes nothing: it gets no tool that writes, and
           besides what Claude Code lets pass as only reading (ls, git log) the one command it may run is `fixtool.py look`. The answer stays in the cache.

  python why.py 0000004c 1030        what look() finds in the 12 s before
"""
import json
import os
import re
import sys
import threading
import time

import numpy as np

import cases
import causes
import events
import fix
import rating
import score
from config import CACHE
from drive import Drive, available
from events import joined, runs
from ingest import DT
from problems import KINDS, RULES

DIR = os.path.join(CACHE, "why")
EASE = .7                      # a rule of events.py is looked at from this share of its limit. By chance 32% of all 13 s windows have something then, 19% at 1
BEFORE, AFTER = 3., 1.         # [s] around the scene
MAX_CHANGES = 16
MAX_TURNS = 80                 # of the AI
SOURCES = ("code", "setting", "car", "nav", "driver", "unknown")
SURE = ("high", "middle", "low")
PARTS = {"CAUSE": "cause", "PROOF": "proof", "FIX": "fix", "GAIN": "gain", "CHECK": "check"}      # GAIN: only analysis.py asks for it

# a state of the car that breaks no rule: the limits of states(). The command of this car stays between -0.5 and +0.4 m/s² (drives 54-61)
FORCE_S = 1.                   # [s] steering force at its maximum. Shorter is common in any turn in town
CAP_DROP = 8.                  # [km/h] slower because of a cap
ALONE_CMD, ALONE_S = -.25, 1.5   # [m/s²], [s] slowing with nobody ahead and no cap
FREE_GAP = 3.5                 # [s] a car ahead further than this is not what holds the car back
SLOW_KPH, SLOW_CMD, SLOW_S = 10., .3, 4.
WEAK_CMD, WEAK_MISS, WEAK_S = -.2, .35, 1.         # [m/s²] slows this much less than asked
LAZY_CMD, LAZY_MISS, LAZY_S = .15, .4, 1.5
JUMP_M = 8.                    # [m] another car ahead from one moment to the next
JUMPS = 3                      # so many changes of the car ahead in JUMPS_S
JUMPS_S = 8.                   # [s]
LEAD_S = 1.                    # [s] a car ahead that stays this long is told in changes()

#        id        (what it is called, likely cause, what can be done). The kinds of problems.py and the states
ADVICE = {
  "signal": ("", "회전 신호를 켜는 조건(거리, 차로, 속도)이 늦게 맞았거나 내비 거리와 실제 위치가 달랐습니다.", "신호를 켜는 조건을 고칠 수 있습니다. 고친 뒤 재생기에서 바로 확인됩니다."),
  "hold": ("", "도는 중에 회전이 끝났다고 잘못 보았습니다.", "회전 끝 판정을 고칠 수 있습니다. 재생기에서 바로 확인됩니다."),
  "end": ("", "회전이 끝났다는 판정이 늦었습니다.", "회전 끝 판정을 고칠 수 있습니다. 재생기에서 바로 확인됩니다."),
  "speed": ("", "회전 감속을 늦게 시작했거나, 엔진브레이크로 줄일 수 있는 것보다 많이 줄여야 했습니다.", "감속 시작을 앞당기거나 회전 목표 속도를 바꿉니다. 'ATC 회전' 탭에서 설정을 바꿔 계산해 볼 수 있습니다."),
  "prompt": ("", "내비 안내가 끊기거나 바뀌었습니다.", "안내를 내보내는 조건을 고칠 수 있습니다. 재생기에서 바로 확인됩니다."),
  "ghost": ("", "안내가 없는데 회전으로 보았습니다.", "신호를 켜는 조건을 고칠 수 있습니다. 재생기에서 바로 확인됩니다."),
  "help": ("", "차가 회전에 필요한 만큼 돌지 못했거나 신호가 늦었습니다.", "신호가 늦었으면 코드로 고치고, 조향 힘이 최대였으면 회전 전에 더 줄여야 합니다."),
  "jerk": ("", "차의 가속 명령이 갑자기 바뀌었습니다. 앞차나 상한이 갑자기 나타나고 사라질 때, 페달 단계가 바뀔 때 생깁니다.", "명령이 바뀌는 속도를 더 부드럽게 고칠 수 있습니다."),
  "track": ("", "조향이 계획보다 늦거나 덜 돌았습니다.", "조향 힘에 여유가 있었으면 조향 계산을 고치고, 최대였으면 속도를 더 낮춰야 합니다."),
  "center": ("", "모델의 길이 차로 가운데와 다르거나, 노면 기울기나 바람에 밀렸습니다.", "늘 같은 쪽이면 조향 보정을 고치고, 한 곳에서만 나면 모델이 그린 길 때문이라 코드로 줄이기 어렵습니다."),
  "shake": ("", "조향이 넘쳤다 돌아오기를 되풀이했습니다.", "조향의 세기나 마찰 보정을 낮춰 볼 수 있습니다."),
  "steer": ("", "차가 가려는 길이 운전자의 생각과 달라 핸들을 돌렸습니다.", "모델의 길이 틀렸는지 영상의 경로 표시로 확인합니다."),
  "gas": ("", "차의 가속이 운전자가 바란 것보다 약했습니다.", "페달 단계(LOW/MID/HIGH)를 올리거나, 그 상황의 가속을 고칩니다."),
  "brake": ("", "차가 가속하려 할 때 운전자는 멈추거나 줄이려 했습니다. 앞의 상황을 차가 늦게 보았을 수 있습니다.", "앞차나 신호를 늦게 본 것인지 확인하고, 그 상황의 가속을 막습니다."),
  "fault": ("", "조향 장치가 오류를 알려 조향이 꺼졌습니다.", "반복되면 조향 명령의 변화가 너무 빠른지, 배선에 문제가 없는지 봅니다."),
  "hard": ("", "앞차나 장애물 때문에 급히 줄였습니다.", "앞차와의 간격을 늘리거나 페달을 더 일찍 떼게 고칩니다."),
  "close": ("", "앞차가 줄이거나 끼어들었는데 엔진브레이크만으로 간격을 벌리지 못했습니다.", "TR GAP을 늘리거나 페달을 더 일찍 떼게 고칩니다."),
  "off": ("브레이크 없이 크루즈가 풀림", "버튼(MAIN, 취소)을 눌렀거나, 안전 조건이나 오류로 풀렸습니다. 그때의 알림을 보세요.", "버튼을 누르지 않았다면 풀린 이유를 코드에서 찾아야 합니다."),
  "manual": ("크루즈와 조향이 꺼져 있었음", "이 장면의 대부분을 운전자가 직접 운전했습니다.", "크루즈나 조향이 켜지지 않은 것이 이상했다면 그 이유를 찾아야 합니다."),
  "force": ("조향 힘이 최대", "이 속도와 굽은 정도에는 조향 힘이 모자랍니다.", causes.WHY["force"][2]),
  "cap": ("상한 때문에 감속", "내비 회전이나 카메라, 제한 속도에 맞춰 줄였습니다.", "너무 일찍 또는 많이 줄였으면 목표 속도나 감속 설정을 바꿉니다. 회전은 'ATC 회전' 탭에서 계산해 볼 수 있습니다."),
  "alone": ("앞차도 상한도 없는데 감속", "모델이 앞의 굽은 길이나 신호, 멈출 곳을 보고 줄였거나 잘못 보았습니다.", "영상에 줄일 이유가 없으면 모델이 잘못 본 것입니다. 그 상황에서 감속을 약하게 하도록 고칠 수 있습니다."),
  "slow": ("설정보다 느리게 달림", "앞차도 상한도 없는데 속도를 올리지 않았습니다.", "페달 단계를 올리거나, 가속을 막은 조건을 코드에서 찾습니다."),
  "weak": ("감속이 명령보다 약함", "이 차는 브레이크를 스스로 밟지 못해 엔진브레이크만큼만 줄입니다.", "더 일찍 페달을 떼거나, 앞차와의 간격을 늘려야 합니다."),
  "lazy": ("가속이 명령보다 약함", "오르막이거나, 페달을 천천히 여는 제한 때문에 명령만큼 나가지 못했습니다.", "페달 단계를 올리거나 페달을 여는 속도를 고칩니다."),
  "jump": ("앞차 인식이 자주 바뀜", "레이더와 모델이 앞차를 놓쳤다 다시 잡았거나, 옆 차로의 차를 앞차로 보았습니다.", "앞차가 바뀔 때 가감속이 출렁였으면 그 변화를 부드럽게 고칠 수 있습니다."),
}


def _n(seconds):
  return max(1, int(round(seconds / DT)))


def limit(d):
  """[km/h] the car may go: the set speed or the cap, whichever is lower; and whether it is the cap."""
  v_set, cap = np.where((d["v_set"] > 0) & (d["v_set"] < 200), d["v_set"], np.inf), np.where((d["cap"] > 0) & (d["cap"] < 200), d["cap"], np.inf)
  return np.minimum(v_set, cap), cap < v_set - 3.


def states(d):
  """What the car did in the whole drive that breaks no rule but may surprise a driver: [{kind, from, to, text}]."""
  t, v, kph, cmd = d.t, d["v"], d["v"] * 3.6, d["accel_cmd"]
  lat, long, gas, brake = (d[k] > 0 for k in ("lat", "long", "gas", "brake"))
  a, top = events.mean(d["a"], .3), limit(d)
  driving, moving = long & ~events.around(gas | brake, .5) & ~d.gap, v > 3.
  far = (d["lead"] <= 0) | (d["lead_d"] > v * FREE_GAP)
  capped = top[1] & (kph > top[0] - 3.)
  out = []

  def add(kind, p, q, text):
    out.append({"kind": kind, "from": float(t[p]), "to": float(t[min(q, len(t)) - 1]), "text": text})

  for p, q in runs(~long)[(0 if len(long) and long[0] else 1):]:
    if kph[p] > 4. and not (brake | gas)[max(0, p - _n(.6)):p + _n(.2)].any() and not d.gap[max(0, p - 1):p + 2].any():
      add("off", p, min(q, p + _n(1.)), f"{kph[p]:.0f}km/h에서 풀림, 조향은 {'켜진 채' if lat[min(p + _n(.3), len(lat) - 1)] else '꺼짐'}")
  for p, q in joined(lat & (np.abs(d["tq"]) >= causes.FULL) & moving, .3):
    if (q - p) * DT >= FORCE_S:
      add("force", p, q, f"{(q - p) * DT:.1f}초 동안 최대, {kph[p]:.0f}km/h")
  for p, q in joined(long & capped, 1.):
    low = p + int(np.argmin(kph[p:q]))
    if kph[p] - kph[low] >= CAP_DROP:
      add("cap", p, low + 1, f"상한 {top[0][p:q].min():.0f}km/h, {kph[p]:.0f} → {kph[low]:.0f}km/h" + (f", 회전 안내 {d['dist'][p]:.0f}m 앞" if d["info"][p] > 0 and 0 < d["dist"][p] <= causes.TURN_M else ""))
  for p, q in joined(driving & moving & far & ~capped & (kph < top[0] + 1.) & (cmd < ALONE_CMD), .5):
    if (q - p) * DT >= ALONE_S:
      add("alone", p, q, f"{(q - p) * DT:.1f}초 동안 명령 {cmd[p:q].min():+.1f}m/s², {kph[p]:.0f} → {kph[q - 1]:.0f}km/h")
  for p, q in joined(driving & moving & far & np.isfinite(top[0]) & (kph < top[0] - SLOW_KPH) & (cmd < SLOW_CMD), .5):
    if (q - p) * DT >= SLOW_S:
      add("slow", p, q, f"설정 {top[0][p]:.0f}km/h인데 {(q - p) * DT:.0f}초 동안 {kph[p:q].mean():.0f}km/h, 명령 {cmd[p:q].mean():+.1f}m/s²")
  for p, q in joined(driving & moving & (events.mean(cmd, .5) < WEAK_CMD) & (a - events.mean(cmd, .5) > WEAK_MISS), .3):
    if (q - p) * DT >= WEAK_S:
      add("weak", p, q, f"{(q - p) * DT:.1f}초 동안 명령 {cmd[p:q].mean():+.1f}m/s², 실제 {a[p:q].mean():+.1f}m/s²")
  for p, q in joined(driving & moving & (cmd > LAZY_CMD) & (events.mean(cmd, .5) - a > LAZY_MISS), .3):
    if (q - p) * DT >= LAZY_S:
      add("lazy", p, q, f"{(q - p) * DT:.1f}초 동안 명령 {cmd[p:q].mean():+.1f}m/s², 실제 {a[p:q].mean():+.1f}m/s², {kph[p]:.0f}km/h")
  jumps = np.flatnonzero(leads(d) & long & moving)
  k = 0
  while k < len(jumps):
    e = int(np.searchsorted(jumps, jumps[k] + _n(JUMPS_S)))
    if e - k >= JUMPS:
      add("jump", jumps[k], jumps[e - 1] + 1, f"{(jumps[e - 1] - jumps[k]) * DT:.0f}초 사이 {e - k}번 바뀜")
      k = e
    else:
      k += 1
  return out


def leads(d):
  """Where the car ahead appears, goes away or becomes another one."""
  on, far = d["lead"] > 0, d["lead_d"]
  new = np.zeros(len(on), bool)
  new[1:] = (on[1:] != on[:-1]) | on[1:] & on[:-1] & (np.abs(np.diff(far)) > JUMP_M)
  return new


def changes(d, a, b, t0):
  """What changed from a to b, in the order of time: [[seconds from t0, text]]."""
  p, q = (int(x) for x in np.searchsorted(d.t, (a, b)))
  out, kph = [], d["v"] * 3.6
  def flips(on, yes, no, least=0.):
    for x, y in joined(on, least) if least else runs(on):
      if (y - x) * DT < least:
        continue
      if p < x < q:
        out.append((x, yes(x) if callable(yes) else yes))
      if no and p < y < q:
        out.append((y, no))
  pedal = (d["gas"] > 0) | (d["brake"] > 0)           # these pause the cruise, and it goes on after: the pedal says it
  flips((d["long"] > 0) | events.around(pedal, .3), lambda i: f"크루즈 켜짐 ({kph[i]:.0f}km/h)", "크루즈 꺼짐")
  flips(d["lat"] > 0, "조향 켜짐", "조향 꺼짐", .2)
  flips(d["brake"] > 0, "운전자가 브레이크 밟음", "브레이크 뗌", .1)
  flips(d["gas"] > 0, "운전자가 가스 밟음", "가스 뗌", .1)
  flips(d["pressed"] > 0, "운전자가 핸들 잡음", "핸들 놓음", .3)
  for k, name in (("lb", "왼쪽"), ("rb", "오른쪽")):
    flips(d[k] > 0, f"{name} 깜빡이 켬", f"{name} 깜빡이 끔", .8)
  for k, name in ((1, "왼쪽"), (2, "오른쪽")):
    flips(d["latch"] == k, f"{name} 회전 신호 켜짐", f"{name} 회전 신호 꺼짐")
  flips(limit(d)[1], lambda i: f"상한 {limit(d)[0][min(i + _n(.5), len(kph) - 1)]:.0f}km/h 시작", "상한 끝")
  far, now = d["lead_d"], None                         # the car ahead that stays for a while: it flickers
  for x, y in runs(events.mean(d["lead"], LEAD_S) > .5):
    if p < x < q:
      out.append((x, f"앞차 나타남 ({far[min(x + _n(LEAD_S / 2), y - 1)]:.0f}m)"))
    if p < y < q:
      out.append((y, f"앞차 사라짐 ({far[max(y - _n(LEAD_S / 2), x)]:.0f}m)"))
  for i in np.flatnonzero(leads(d) & (d["lead"] > 0)):
    i, h = int(i), _n(LEAD_S / 2)
    if p < i < q and i >= h and (d["lead"][i - h:i + h] > 0).all():
      before, after = float(np.median(far[i - h:i])), float(np.median(far[i:i + h]))
      if abs(after - before) > JUMP_M and (now is None or i - now > h):
        out.append((i, f"앞차 바뀜 ({before:.0f} → {after:.0f}m)"))
        now = i
  for t, kind, text in d.texts:
    if kind == "alert" and text and a < t < b and "북마크" not in text and "Bookmark" not in text:
      out.append((int(np.searchsorted(d.t, t)), "알림: " + text.replace("\n", " ")[:60]))
  out.sort(key=lambda x: x[0])
  return [[round(float(d.t[min(i, len(d.t) - 1)] - t0), 1), text] for i, text in out[-MAX_CHANGES:]]


def look(m, others=()):
  """m: a moment of problems.py with its kind. others: the navigation problems of the same drive. {"changes", "found", "minutes"}.
  found: [{kind, name, text, dt, over, count, cause, todo, limit}], the likeliest first. over: past the limit of its rule, None when it has no rule."""
  segments = available().get(m["route"])
  d = Drive(m["route"], segments) if segments else None
  if d is None or not d.ok:
    return {"changes": [], "found": [], "minutes": 0}
  a, b = m["from"] - (0. if m["kind"] == "mark" else BEFORE), m["to"] + AFTER
  turns = score.find_turns(d)
  strict = [e for e in events.detect(d, turns) if e["kind"] != "mark"]
  soft = [e for e in events.detect(d, turns, EASE) if e["kind"] != "mark" and not any(s["kind"] == e["kind"] and s["from"] <= e["to"] and e["from"] <= s["to"] for s in strict)]
  every = [*({**e, "over": True} for e in strict), *({**o, "over": True, "level": o.get("level", 1)} for o in others),
           *({**e, "over": False} for e in soft), *({**e, "over": None} for e in states(d))]
  hit = lambda e: e["from"] < b and e["to"] > a
  found = {}
  for e in every:
    if not hit(e) or e["kind"] in found and found[e["kind"]]["over"]:
      continue
    name, cause, todo = ADVICE[e["kind"]]
    why = e.get("cause")
    if why:
      _, what, instead = causes.WHY[why[0]]
      cause, todo = f"{what} {why[1]}.", instead
    found[e["kind"]] = {"kind": e["kind"], "name": name or KINDS[e["kind"]][0], "text": e["text"], "dt": round(e["from"] - m["t"], 1), "over": e["over"], "level": e.get("level", 1),
                        "count": sum(x["kind"] == e["kind"] for x in every), "cause": cause, "todo": todo, "limit": bool(why), "rule": RULES.get(e["kind"], "")}
  s = slice(*(int(x) for x in np.searchsorted(d.t, (a, b))))
  if s.stop > s.start and max((d["long"][s] > 0).mean(), (d["lat"][s] > 0).mean()) < .2:
    name, cause, todo = ADVICE["manual"]
    found["manual"] = {"kind": "manual", "name": name, "text": "", "dt": None, "over": None, "level": 1, "count": 0, "cause": cause, "todo": todo, "limit": False, "rule": ""}
  if "track" in found and found["track"]["limit"] or "help" in found and found["help"]["limit"]:
    found.pop("force", None)                           # said already
  order = sorted(found.values(), key=lambda x: (x["kind"] != m["kind"], not x["over"], -x["level"], x["over"] is not None, x["count"]))
  return {"changes": changes(d, a, b, m["t"]), "found": order, "minutes": round(len(d.t) * DT / 60)}


# *** the AI ***

def brief(m, note, seen):
  """The question. seen: look()."""
  commits, after = cases.since([m["git"]])
  lines = ["너는 콤마 페달을 단 쉐보레 이퀴녹스용 FrogPilot 주행 기록을 분석한다. 아래 장면이 왜 이상했는지 원인을 찾고 해결책을 제안하라. 코드는 고치지 않는다. 읽고 분석만 한다.", "",
           "## 장면", f"주행 {m['route'][:8]}, 시각 {m['t']:.1f}, 그 주행의 코드 {m['git']}: {m['text']}"]
  if m["kind"] == "mark":
    lines += ["운전자가 달리다가 이상하다고 느껴 버튼을 눌렀다. 누른 시각이므로 실제 일은 보통 그 1~12초 전에 났다."]
  else:
    lines += [f"재생기가 찾은 문제: {KINDS[m['kind']][0]}. 기준: {RULES[m['kind']]}."]
  lines += ["무엇이 이상했는지 운전자가 적은 말: " + (note or "없음. 로그에서 운전자가 느꼈을 만한 것을 찾되, 짐작이면 짐작이라고 쓴다."), ""]
  if seen["changes"]:
    lines += ["## 그 앞에 바뀐 것 (시각 기준 초)", *(f"- {dt:+.1f}: {text}" for dt, text in seen["changes"]), ""]
  if seen["found"]:
    lines += ["## 재생기가 로그에서 자동으로 찾은 후보 (답이 아닐 수 있다)", *(f"- {x['name']}: {x['text']}" + ({True: " (기준 넘음)", False: " (기준에는 못 미침)", None: ""}[x["over"]]) + (f", 이 주행에서 모두 {x['count']}번" if x["count"] else "") for x in seen["found"]), ""]
  lines += rating.brief([m["route"]])
  if commits:
    lines += [f"## 이 주행 뒤에 들어간 수정 {after.get(m['git'], len(commits))}개 (새것이 위)", *(f"- {c}" for c in commits[:40]), "원인이 이 가운데 하나로 이미 고쳐졌으면 그 커밋을 적는다.", ""]
  lines += [
    "## 쓸 수 있는 명령", "Bash로는 아래 명령만 된다. `&&`나 `|`, `>` 없이 그대로 쓴다. 파일은 Read, Grep, Glob으로 읽는다. 파일을 고치거나 만들 수 없다.",
    f"- `python {fix.TOOL} look {m['route'][:8]} {m['t']:.1f} --back 20 --forward 5 --step 1 --atc` : 그때 차가 본 것과 한 것. `--step 0.2`로 자세히 볼 수 있다. `--atc`는 내비 회전의 신호, 상한, 안내.", "",
    "## 순서", "1. look으로 장면을 보고 이상한 순간을 찾는다. 2. 그 순간에 그 값을 만든 코드를 찾아 읽는다(차 코드는 frogpilot/, selfdrive/controls/, opendbc_repo/opendbc/car/gm/). 3. 로그의 값과 코드가 맞는지 확인한다. 맞지 않으면 다른 원인을 찾는다.", "",
    "## 지킬 것", "- 해결책도 이 규칙 안에서 제안한다: 페달 최대 0.85, 1km/h 미만 페달 금지, 브레이크와 MAIN 일시정지 규칙은 그대로, 페달을 갑자기 완전히 떼지 않음, 항상 D로 달림, 판다 안전 코드는 건드리지 않음. 이 차는 브레이크를 스스로 밟지 못한다.",
    "- .claude/skills/equinox-auto-analyze/requirements.md에 사용자의 요구가 있다.", "- git, 콤마3 접속은 하지 않는다. CLAUDE.md의 세션 시작 절차도 따르지 않는다.",
    "- 확인한 것과 짐작을 나눠 쓴다. 근거가 부족하면 SURE를 low로 쓴다.", "",
    "## 마지막 글", "한국어로 쉽고 짧게, 아래 이름표를 줄 맨 앞에 그대로 써서 이 순서로만 쓴다. 다른 글은 쓰지 않는다.",
    "SOURCE: code(차 코드), setting(설정이 취향과 다름), car(차의 한계: 조향 힘, 브레이크 없음), nav(내비, 노면, 모델이 잘못 봄), driver(운전자가 다르게 가려 함), unknown 중 하나",
    "SURE: high, middle, low 중 하나", "CAUSE: 원인. 두 문장 이내", "PROOF: 근거가 된 로그의 값과 시각, 코드의 파일과 줄. 네 줄 이내",
    "FIX: 해결책. 무엇을 어떻게 바꾸면 되는지. 코드면 파일과 함수, 설정이면 이름과 값. 고칠 것이 없으면 그 이유", "CHECK: 고친 뒤 재생기나 다음 주행에서 무엇을 보면 되는지. 한 문장"]
  return "\n".join(lines)


def split(text):
  """The parts of the AI's answer: {source, sure, cause, proof, fix, check}. Without the labels all of it is the cause."""
  out, now = {"source": "unknown", "sure": "low"}, None
  for line in text.strip().splitlines():
    k = re.match(r"\W*(SOURCE|SURE|CAUSE|PROOF|FIX|GAIN|CHECK)\W*?:(?:\*\*)?\s*(.*)", line)
    if k and k.group(1) in ("SOURCE", "SURE"):
      word, known = re.match(r"\W*(\w*)", k.group(2)).group(1).lower(), SOURCES if k.group(1) == "SOURCE" else SURE
      now = None
      if word in known:
        out[k.group(1).lower()] = word
    elif k:
      now = PARTS[k.group(1)]
      out[now] = [k.group(2)]
    elif now:
      out[now].append(line)
  out = {k: "\n".join(v).strip()[:4000] if isinstance(v, list) else v for k, v in out.items()}
  return out if out.get("cause") else {**out, "cause": text.strip()[:4000]}


class Ask:
  """One question at a time, each with a key its answer is kept under. analysis.py asks about a whole drive with it."""
  dir, turns, first = DIR, MAX_TURNS, "장면의 로그를 읽는 중"
  taken = "다른 장면의 원인을 찾는 중입니다. 끝난 뒤 다시 눌러 주세요."

  def __init__(self):
    self.lock, self.process, self.stopping, self.now = threading.Lock(), None, False, None

  def question(self, m, note, others):
    return brief(m, note, look(m, others))

  def answer(self, text, m, others):
    return split(text)

  def path(self, key):
    return os.path.join(self.dir, re.sub(r"[^\w.-]", "_", key) + ".json")

  def read(self, key):
    """The running or the last question about a moment, or None. After one that failed: the answer from before, with the error."""
    now = self.now if self.now and self.now["key"] == key else None
    if now and now["step"] in ("run", "done"):
      return now
    kept = self.kept(key)
    return kept | ({"error": now["error"]} if now else {}) if kept else now

  def kept(self, key):
    """The last answer, or None."""
    try:
      with open(self.path(key), encoding="utf8") as f:
        return json.load(f)
    except (OSError, ValueError):
      return None

  def keep(self, job):
    self.write(job["key"], job)

  def write(self, key, data):
    path = self.path(key)
    with open(path + ".tmp", "w", encoding="utf8") as f:
      json.dump(data, f, ensure_ascii=False)
    os.replace(path + ".tmp", path)

  def busy(self):
    return self.now is not None and self.now["step"] == "run"

  def start(self, m, note, others):
    state = fix.ai_state()
    if not state["installed"] or not state["signed_in"]:
      raise fix.FixError("Claude Code에 로그인이 필요합니다. '문제점' 화면 아래의 안내를 따라 주세요." if state["installed"] else "Claude Code가 이 PC에 설치되어 있지 않습니다. '문제점' 화면 아래의 안내를 따라 주세요.")
    with self.lock:
      if self.busy():
        raise fix.FixError(self.taken)
      self.stopping, self.now = False, {"key": m["key"], "step": "run", "note": note, "began": time.time(), "log": [], "error": None}
    threading.Thread(target=self.run, args=(self.now, m, note, others), daemon=True).start()

  def stop(self):
    self.stopping = True
    fix.end(self.process)

  def started(self, process):
    self.process = process
    if self.stopping:
      fix.end(process)

  def run(self, job, m, note, others):
    say = lambda text: job.update(log=[*job["log"], text[:400]][-200:])
    done = {}
    try:
      os.makedirs(self.dir, exist_ok=True)
      say(self.first)
      text = self.question(m, note, others)
      if self.stopping:
        raise fix.FixError("멈춤")
      args = fix.arguments(fix.claude(), tools="Read,Grep,Glob,Bash", commands=("look ",), turns=self.turns, mode=fix.READ_ONLY)
      done = {"step": "done", **self.answer(fix.talk(args, text, fix.REPO, fix.clean_env() | fix.AI_ENV, self.dir, say, self.started), m, others)}
    except Exception as e:
      done = {"step": "failed", "error": str(e) if isinstance(e, fix.FixError) else repr(e)[:300]}
    finally:
      if self.stopping:
        done = {"step": "stopped", "error": None}
      self.process = None
      job.update(done, ended=time.time())
      if job["step"] == "done":                        # a question that failed leaves the answer from before
        self.keep(job)


def main():
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  route, t = next(r for r in available() if r.startswith(sys.argv[1])), float(sys.argv[2])
  got = look({"kind": "mark", "route": route, "t": t, "from": t - events.MARK_BEFORE, "to": t + events.MARK_AFTER})
  for dt, text in got["changes"]:
    print(f"{dt:+6.1f}  {text}")
  for x in got["found"]:
    print({True: "OVER ", False: "below", None: "state"}[x["over"]], x["name"], "|", x["text"], f"| {x['count']}x in {got['minutes']} min\n        {x['cause']}\n        {x['todo']}")


if __name__ == "__main__":
  main()
