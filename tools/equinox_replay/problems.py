"""Everything that went wrong in the drives, as one list of problems: the moments that break a rule of events.py and the navigation
turns that failed (judge.py). RULES says for every kind what makes a moment a problem.

One problem = one kind of fault, with every moment it happened. The turns are judged with the code in the working folder, so a turn
that failed in the car and passes now is not a problem any more: it is only counted as already fixed.
"""
import events
import judge

LIB = "frogpilot/controls/lib/"
SAME_S = 5.          # [s]
#        id          title                                 area         replay  where the cause usually is
KINDS = {
  "signal": ("회전 신호가 없거나 늦음", "ATC", True, (LIB + "equinox_desire.py", LIB + "equinox_auto_turn_control.py")),
  "hold":   ("도는 중에 회전 신호가 꺼짐", "ATC", True, (LIB + "equinox_desire.py",)),
  "end":    ("회전이 끝나도 신호가 남음", "ATC", True, (LIB + "equinox_desire.py",)),
  "speed":  ("회전 진입 속도가 높음", "ATC", True, (LIB + "equinox_atc.py", LIB + "equinox_auto_turn_control.py", LIB + "equinox_speed_limiter.py")),
  "prompt": ("회전 안내가 없거나 여러 번 나옴", "ATC", True, (LIB + "equinox_atc.py",)),
  "ghost":  ("안내가 없는데 회전 신호가 켜짐", "ATC", True, (LIB + "equinox_desire.py",)),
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
RULES = {**judge.RULES, **events.RULES}          # {kind: what makes a moment a problem}
SIDE = {"left": "좌회전", "right": "우회전"}


def collect(results, atc):
  """results: score.score_all(). atc: {route: judge.summary()}. [{id, title, area, replay, rule, drives, moments, fixed}], the worst first.
  A moment has a level: 2 is clearly past the limit of its rule, 1 is past it."""
  found = {k: {"id": k, "title": t, "area": a, "replay": r, "rule": RULES[k], "worst": 0, "drives": 0, "moments": [], "fixed": 0}
           for k, (t, a, r, _) in KINDS.items()}

  def add(kind, r, t, text, level, **more):
    found[kind]["moments"].append({"key": f"{kind}@{r['route']}@{t:.1f}", "route": r["route"], "label": r["label"], "start": r["start"], "git": r.get("git", ""),
                                   "t": round(t, 2), "t0": r.get("t0"), "text": text, "level": level, **more})

  for r in results:
    check = atc.get(r["route"])
    solved = []                                  # turns whose late signal is on time with the code of now
    for q in check["turns"] if check else []:
      now = q["now"] or q["car"]
      bad = [k for k in judge.ITEMS if now["verdict"] == "fail" and now["items"][k][0] == "fail"]
      for k in bad:
        late = k == "signal" and (now["lead"] is None or now["lead"] < judge.LEAD_S / 2)
        add(k, r, q["t"], f"{SIDE[q['side']]} {q['angle']}°: {now['items'][k][1]}", 2 if late else 1, side=q["side"])
      if q["car"]["verdict"] == "fail":
        for k in judge.ITEMS:
          if q["car"]["items"][k][0] == "fail" and k not in bad:
            found[k]["fixed"] += 1
      if q["car"]["items"]["signal"][0] == "fail" and now["items"]["signal"][0] == "pass":
        solved.append(q["t"])
    if check:
      ghosts = check["ghosts"]["now"] if check["ghosts"]["now"] is not None else check["ghosts"]["car"]
      for t, side in ghosts or []:
        add("ghost", r, t, "왼쪽 신호" if side == "left" else "오른쪽 신호", 1, side=side)
      found["ghost"]["fixed"] += max(0, len(check["ghosts"]["car"] or []) - len(ghosts or []))
    for e in r.get("events") or []:
      late = e["kind"] == "help" and any(abs(t - e["t"]) < 1. for t in solved)
      add(e["kind"], r, e["t"], e["text"] + (" (그때는 신호가 늦었고, 신호는 지금 코드에서 해결됨)" if late else ""), e["level"])
  out = []
  for p in found.values():
    if not p["moments"] and not p["fixed"]:
      continue
    p["moments"].sort(key=lambda m: (-m["level"], -(m["start"] or 0), m["t"]))
    p["worst"] = sum(m["level"] > 1 for m in p["moments"])
    p["drives"] = len({m["route"] for m in p["moments"]})
    out.append(p)
  return sorted(out, key=lambda p: (not p["moments"], -p["worst"], -len(p["moments"])))


def mark(found, marks):
  """Adds what the AI has fixed. A moment the replay confirms is gone from the list: it comes back as done, for the owner to see. One that
  only the road can confirm stays, with the mark."""
  by = {p["id"]: p for p in found}
  here = set()
  for key, q in list(marks.items()):             # an event found by other limits since then can start a little earlier or later
    kind, route, t = q["moment"]["kind"], q["moment"]["route"], q["moment"]["t"]
    if kind in events.RULES:
      del marks[key]
      near = [m for m in by.get(kind, {"moments": []})["moments"] if m["route"] == route and abs(m["t"] - t) < SAME_S]
      if near:
        marks[min(near, key=lambda m: abs(m["t"] - t))["key"]] = q
  for p in found:
    p["done"] = []
    for m in p["moments"]:
      if m["key"] in marks:
        here.add(m["key"])
        q = marks[m["key"]]
        m["ai"] = {"job": q["job"], "in_car": q["in_car"], "sure": False, "fixed": q["fixed"]}
  for key, q in marks.items():
    kind = q["moment"]["kind"]
    if key in here or kind not in KINDS or not q["fixed"]:
      continue
    if kind not in by:
      title, area, replay, _ = KINDS[kind]
      by[kind] = {"id": kind, "title": title, "area": area, "replay": replay, "rule": RULES[kind], "worst": 0, "drives": 0, "moments": [], "fixed": 0, "done": []}
      found.append(by[kind])
    by[kind]["done"].append({**q["moment"], "ai": {"job": q["job"], "in_car": q["in_car"], "sure": True, "fixed": True}})
  return found
