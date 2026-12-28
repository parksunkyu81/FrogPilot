"""Everything that went wrong in the drives, as one list of problems: the moments that break a rule of events.py and the navigation
turns that failed (judge.py). RULES says for every kind what makes a moment a problem.

One problem = one kind of fault, with every moment it happened. The turns are judged with the code in the working folder, so a turn
that failed in the car and passes now is not a problem any more: it is only counted as already fixed.
"""
import events
import judge
import lane_monitor

LIB = "frogpilot/controls/lib/"
#        id          title                                 area         replay  where the cause usually is
KINDS = {
  "signal": ("회전 신호가 없거나 늦음", "ATC", True, (LIB + "equinox_desire.py", LIB + "equinox_auto_turn_control.py")),
  "hold":   ("도는 중에 회전 신호가 꺼짐", "ATC", True, (LIB + "equinox_desire.py",)),
  "end":    ("회전이 끝나도 신호가 남음", "ATC", True, (LIB + "equinox_desire.py",)),
  "speed":  ("회전 진입 속도가 높음", "ATC", True, (LIB + "equinox_atc.py", LIB + "equinox_auto_turn_control.py", LIB + "equinox_speed_limiter.py")),
  "prompt": ("회전 안내가 없거나 여러 번 나옴", "ATC", True, (LIB + "equinox_atc.py",)),
  "ghost":  ("안내가 없는데 회전 신호가 켜짐", "ATC", True, (LIB + "equinox_desire.py",)),
  "memory": ("차선 기억이 운전자와 다르게 판단함", "ATC", True, (LIB + "equinox_lane_memory.py", LIB + "equinox_desire.py")),
  "back":   ("기억으로 시작한 차선변경이 실패함", "ATC", False, (LIB + "equinox_lane_memory.py", LIB + "equinox_desire.py")),
  "help":   ("회전 중 핸들을 도와줌", "ATC", False, (LIB + "equinox_turn_help.py", LIB + "equinox_desire.py", LIB + "equinox_corner.py")),
  "jerk":   ("가감속이 급함", "가감속", False, (LIB + "equinox_pedal_level.py", LIB + "equinox_pedal_resume.py", LIB + "equinox_catch_up.py",
                                      LIB + "frogpilot_acceleration.py", "opendbc_repo/opendbc/car/gm/carcontroller.py")),
  "track":  ("계획한 길에서 벗어남", "조향", False, (LIB + "neural_network_feedforward.py", "selfdrive/controls/lib/latcontrol_torque.py")),
  "center": ("차로 가운데에서 벗어남", "조향", False, ("selfdrive/controls/lib/latcontrol_torque.py",)),
  "shake":  ("좌우로 흔들림", "조향", False, ("selfdrive/controls/lib/latcontrol_torque.py", LIB + "neural_network_feedforward.py")),
  "steer":  ("핸들을 직접 잡음", "운전자 개입", False, (LIB + "equinox_corner.py", "selfdrive/controls/controlsd.py")),
  "gas":    ("가스를 밟음", "운전자 개입", False, (LIB + "equinox_pedal_level.py", LIB + "equinox_launch.py", LIB + "equinox_catch_up.py")),
  "brake":  ("브레이크를 밟음", "운전자 개입", False, (LIB + "equinox_engine_brake.py", LIB + "equinox_follow_gap.py", LIB + "equinox_stop_coast.py")),
  "fault":  ("조향 오류", "안전", False, ("opendbc_repo/opendbc/car/gm/carcontroller.py", LIB + "equinox_steer_cutoff.py")),
  "hard":   ("급감속", "안전", False, (LIB + "equinox_engine_brake.py", LIB + "equinox_follow_gap.py")),
  "close":  ("앞차와 너무 가까움", "안전", False, (LIB + "equinox_follow_gap.py", LIB + "equinox_catch_up.py")),
}
RULES = {**judge.RULES, **events.RULES, "memory": lane_monitor.RULE, "back": lane_monitor.RULE_BACK}          # {kind: what makes a moment a problem}
SIDE = {"left": "좌회전", "right": "우회전"}


def turn_span(kind, t, end):
  """(from, to) of what failed in a turn from t to end: the part of it that the window plays."""
  return {"signal": (t - 3., end), "hold": (t, end), "end": (end, end + judge.OFF_S + 1.), "speed": (t - 5., t + 1.), "prompt": (t - 20., t)}[kind]


def collect(results, atc, every=False, memory=None):
  """results: score.score_all(). atc: {route: judge.summary()}. memory: lane_monitor.Monitor.problems(). [{id, title, area, replay, rule, drives, moments, fixed}], the worst first.
  A moment has a level: 2 is clearly past the limit of its rule, 1 is past it. every: also the kinds without a moment (for cases.sort())."""
  found = {k: {"id": k, "title": t, "area": a, "replay": r, "rule": RULES[k], "worst": 0, "drives": 0, "moments": [], "fixed": 0}
           for k, (t, a, r, _) in KINDS.items()}

  def add(kind, r, t, span, text, level, **more):
    found[kind]["moments"].append({"key": f"{kind}@{r['route']}@{t:.1f}", "route": r["route"], "label": r["label"], "start": r["start"], "git": r.get("git", ""),
                                   "t": round(t, 2), "from": round(span[0], 2), "to": round(span[1], 2), "t0": r.get("t0"), "text": text, "level": level, **more})

  for r in results:
    check = atc.get(r["route"])
    solved = []                                  # turns whose late signal is on time with the code of now
    for q in check["turns"] if check else []:
      now = q["now"] or q["car"]
      end = next((x["end"] for x in r.get("turns") or [] if abs(x["t"] - q["t"]) < .1), q["t"] + 8.)      # a short drive keeps no turns
      bad = [k for k in judge.ITEMS if now["verdict"] == "fail" and now["items"][k][0] == "fail"]
      for k in bad:
        late = k == "signal" and (now["lead"] is None or now["lead"] < judge.LEAD_S / 2)
        add(k, r, q["t"], turn_span(k, q["t"], end), f"{SIDE[q['side']]} {q['angle']}°: {now['items'][k][1]}", 2 if late else 1, side=q["side"])
      if q["car"]["verdict"] == "fail":
        for k in judge.ITEMS:
          if q["car"]["items"][k][0] == "fail" and k not in bad:
            found[k]["fixed"] += 1
      if q["car"]["items"]["signal"][0] == "fail" and now["items"]["signal"][0] == "pass":
        solved.append(q["t"])
    if check:
      ghosts = check["ghosts"]["now"] if check["ghosts"]["now"] is not None else check["ghosts"]["car"]
      for t, side in ghosts or []:
        add("ghost", r, t, (t, t + 3.), "왼쪽 신호" if side == "left" else "오른쪽 신호", 1, side=side)
      found["ghost"]["fixed"] += max(0, len(check["ghosts"]["car"] or []) - len(ghosts or []))
    for m in (memory or {}).get(r["route"], []):
      add(m["kind"], r, m["t"], (m["from"], m["to"]), m["text"], m["level"], side=m["side"])
    for e in r.get("events") or []:
      late = e["kind"] == "help" and any(abs(t - e["t"]) < 1. for t in solved)
      add(e["kind"], r, e["t"], (e["from"], e["to"]), e["text"] + (" (그때는 신호가 늦었고, 신호는 지금 코드에서 해결됨)" if late else ""), e["level"], **{k: e.get(k) for k in ("kph", "turn", "way", "cause", "at")})
  out = []
  for p in found.values():
    if not p["moments"] and not p["fixed"] and not every:
      continue
    p["moments"].sort(key=lambda m: (-m["level"], -(m["start"] or 0), m["t"]))
    p["worst"] = sum(m["level"] > 1 for m in p["moments"])
    p["drives"] = len({m["route"] for m in p["moments"]})
    out.append(p)
  return sorted(out, key=lambda p: (not p["moments"], -p["worst"], -len(p["moments"])))
