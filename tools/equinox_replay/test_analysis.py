"""python test_analysis.py: what of an AI's words about a drive is matched to its scenes, kept, and may go on to an AI fix (analysis.py). No logs, no AI."""
import os
import tempfile
import time

import analysis
import cases
import fix
import rating
import why

ROUTE, OTHER = "0000004c--f6b74c3d9a", "0000004d--f6b74c3d9b"


def moment(kind, t, case="open", route=ROUTE, **more):
  return {"key": f"{kind}@{route}@{t:.1f}", "kind": kind, "route": route, "t": t, "from": t - 1., "to": t + 2., "text": "글", "level": 1, "case": case, "reason": None, "why": ""} | more


def listed(*moments):
  out = {}
  for m in moments:
    p = out.setdefault(m["kind"], {"id": m["kind"], "title": m["kind"], "area": "", "moments": [], "aside": []})
    p["moments" if m["case"] in cases.COUNTED else "aside"].append({k: v for k, v in m.items() if k != "kind"})
  return list(out.values())


def drive(route=ROUTE, km=20., speed=30., total=70., **metrics):
  return {"route": route, "label": "2026-12-30 09:00", "start": 1., "km": km, "speed": speed, "minutes": 40., "git": "c3a235e29", "total": total, "metrics": metrics, "parts": {}, "scenes": []}


ANSWER = """SUMMARY: 무난했다.
가스를 자주 밟았다.
ANSWER: 앞차 때문이다.

**FINDING:** 출발이 늦다
SOURCE: code
SURE: middle
SCENES: gas 100.0, 200.4, `track 100.0`, gas 999.0
CAUSE: 명령이 작다.
PROOF: 100.0에 명령 0.03
FIX: equinox_launch.py
GAIN: 0.4초 빨라진다
CHECK: 가스 횟수
FINDING: 핸들
SOURCE: driver
SURE: low
CAUSE: 비켜 갔다.
"""


def test_the_answer_is_split_and_its_scenes_are_found():
  a = analysis.split(ANSWER, [moment("gas", 100.), moment("gas", 200.), moment("steer", 100.1)])
  assert a["summary"] == "무난했다.\n가스를 자주 밟았다." and a["reply"] == "앞차 때문이다."
  one, two = a["findings"]
  assert (one["title"], one["source"], one["sure"], one["cause"], one["gain"], one["check"]) == ("출발이 늦다", "code", "middle", "명령이 작다.", "0.4초 빨라진다", "가스 횟수")
  assert [(s["kind"], s["t"], s["key"] is not None) for s in one["scenes"]] == [("gas", 100., True), ("gas", 200., True), ("track", 100., False), ("gas", 999., False)]
  assert (two["source"], two["gain"], two["scenes"]) == ("driver", "", [])


def test_words_without_labels_are_the_summary():
  assert analysis.split("그냥 글", []) == {"summary": "그냥 글", "reply": "", "findings": []}


def test_only_an_open_problem_can_go_on_to_a_fix():
  was = [moment("gas", 100.), moment("gas", 200.), moment("track", 300.), moment("jerk", 400.)]
  answer = {"key": ROUTE, **analysis.split("SUMMARY: 글\nFINDING: 하나\nSCENES: gas 100.0, gas 200.0, track 300.0, jerk 400.0, gas 777.0\nCAUSE: 글", was)}
  now = listed(moment("gas", 100.), moment("gas", 200., "checking"), moment("track", 300., "limit", reason="force"), moment("gas", 100., route=OTHER))
  scenes = analysis.today(answer, now)["findings"][0]["scenes"]
  assert [(s["case"], s["open"]) for s in scenes] == [("open", True), ("checking", False), ("limit", False), ("gone", False), (None, False)]
  assert scenes[2]["word"] == "조향 힘 한계" and scenes[0]["from"] == 99.
  assert "case" not in answer["findings"][0]["scenes"][0]                    # what was kept stays as it was


def finding(scene="gas 100.0", **parts):
  return "FINDING: 글\n" + "\n".join(f"{k}: {v}" for k, v in ({"SOURCE": "code", "SURE": "middle", "SCENES": scene, "CAUSE": "글", "FIX": "equinox_launch.py", "GAIN": "0.4초"} | parts).items() if v)


def seen(text, now, ended=1e9, drop=()):
  """How many findings of the answer the window shows."""
  a = {"key": ROUTE, "ended": ended, **analysis.split(text, [moment("gas", 100.), moment("gas", 200.)])}
  a["findings"] = [{k: v for k, v in x.items() if k not in drop} for x in a["findings"]]
  return len(analysis.shown(a, now)["findings"])


def test_only_what_can_be_changed_and_helps_is_shown():
  now = listed(moment("gas", 100.), moment("gas", 200., "checking"))
  assert seen(finding(), now) == seen(finding(SOURCE="setting", SURE="high"), now) == 1
  for source in ("car", "nav", "driver", "unknown"):
    assert seen(finding(SOURCE=source, SURE="high"), now) == 0
  for parts in ({"SURE": "low"}, {"FIX": ""}, {"GAIN": ""}, {"GAIN": "알 수 없다"}, {"FIX": "고칠 것 없음. 차의 한계다."}, {"FIX": "한 번뿐이라 지금은 고치지 않는다. 되풀이되면 본다."}):
    assert seen(finding(**parts), now) == 0, parts
  assert seen(finding("gas 200.0"), now) == seen(finding("gas 777.0"), now) == 0        # fixed already, no scene of the list
  assert seen(finding(FIX="지금은 0.2초 뒤에 켜는데 바로 켠다"), now) == 1
  assert seen(finding(GAIN=""), now, drop=("gain",)) == 1                               # an answer from before the gain was asked for


def test_what_a_fix_tried_in_vain_is_not_shown_again():
  tried = listed(moment("gas", 100., looked=True, job="20270101-134235"))
  at = lambda day: time.mktime((2027, 1, day, 12, 0, 0, 0, 0, -1))
  assert seen(finding(), tried, at(1)) == 0
  assert seen(finding(), tried, at(2)) == 1                                             # the AI knew of it and has another way


def test_a_bad_rating_alone_opens_nothing():
  f = analysis.facts(drive(), [drive()], [], {"stars": 1, "time": None, "km": 20., "part": False, "compare": None})
  a = analysis.today({"key": ROUTE, **analysis.split("SUMMARY: 별이 낮다\nFINDING: 별이 낮다\nSOURCE: code\nSCENES: gas 100.0\nCAUSE: 별", analysis.scenes_of(f))}, [])
  assert f["problems"] == [] and not any(s["open"] for x in a["findings"] for s in x["scenes"])


def test_a_scene_found_again_a_little_later_is_the_same():
  answer = {"key": ROUTE, **analysis.split("FINDING: 하나\nSCENES: gas 100.0\nCAUSE: 글", [moment("gas", 100.)])}
  s = analysis.today(answer, listed(moment("gas", 101.5)))["findings"][0]["scenes"][0]
  assert s["open"] and s["key"] == f"gas@{ROUTE}@101.5"


def test_the_indicators_of_one_drive():
  found = listed(moment("gas", 200., level=2), moment("gas", 100., "again"), moment("gas", 300., "solved"), moment("gas", 50., "limit", reason="driver"), moment("gas", 1., route=OTHER), moment("jerk", 5., route=OTHER))
  others = [drive(OTHER, gas=x) for x in (1., 2., 6.)] + [drive(OTHER, speed=90., gas=50.)] * 3
  f = analysis.facts(drive(gas=4.), others, found, None, {"gas": 7, "brake": 3, "jerk": 1})
  assert [(m["id"], m["value"], m["usual"]) for m in f["metrics"]] == [("gas", 4., 2.)] and f["like"] == 3
  p, = f["problems"]
  assert (p["left"], p["worst"], p["aside"], p["reasons"]) == (2, 1, {"solved": 1}, {"driver": 1}) and [m["t"] for m in p["moments"]] == [50., 100., 200., 300.]
  assert [(h["id"], h["count"]) for h in f["hands"]] == [("brake", 3), ("gas", 7)] and f["rating"] is None


def test_a_drive_too_short_for_a_score():
  r = {"route": ROUTE, "label": "x", "start": 1., "km": 1.8, "git": "c3a235e29", "total": None, "t0": 0., "events": []}
  f = analysis.facts(r, [r, drive(OTHER)], [])
  assert f["metrics"] == [] and f["hands"] == [] and "점수가 없다" in analysis.brief(f, "")


def test_the_text_for_the_ai():
  rating.last = dict
  f = analysis.facts(drive(gas=4.), [], listed(moment("gas", 200., level=2), moment("gas", 300., "solved")), {"stars": 2, "time": None, "km": 20., "part": False, "compare": None})
  text = analysis.brief(f, "왜 느렸나?")
  assert "gas 200.0: 글 (심함)" in text and "gas 300.0" not in text and "해결됨 1번" in text
  assert "왜 느렸나?" in text and "ANSWER:" in text and "별 2개" in text and "평가만으로 값을 바꾸지 않는다" in text
  assert "GAIN:" in text and "unknown 중 하나" not in text
  assert "ANSWER:" not in analysis.brief(f, "")


def ask(folder, words, seen=None):
  """An Ask whose AI says these words."""
  a = analysis.Ask()
  a.dir = folder
  a.question = lambda m, note, others: a.now.update(code={"commit": "c" * 40, "dirty": False}, km=20., stars=None, total=70.) or "글"
  def talk(args, text, folder, env, logs, say, started):
    if seen is not None:
      seen.append(args)
    if isinstance(words, Exception):
      raise words
    return words
  fix.talk, fix.claude = talk, lambda: "claude.exe"
  a.now = {"key": ROUTE, "step": "run", "note": "말", "began": 1., "log": [], "error": None}
  a.run(a.now, {"key": ROUTE, "facts": {"problems": [{"moments": [moment("gas", 100.)]}]}, "before": []}, "말", None)
  return a


def test_answers_are_kept_with_the_drive():
  with tempfile.TemporaryDirectory() as folder:
    for i in range(analysis.KEPT + 2):
      a = ask(folder, f"SUMMARY: {i}\nFINDING: 하나\nSCENES: gas 100.0\nCAUSE: 글")
    again = analysis.Ask()                     # the program was closed and opened
    again.dir = folder
    assert again.has(ROUTE) and not again.has(OTHER) and again.read(OTHER) is None
    assert [x["summary"] for x in again.all(ROUTE)] == ["6", "5", "4", "3", "2"]
    last = again.read(ROUTE)
    assert (last["step"], last["note"], last["code"]["commit"], last["findings"][0]["scenes"][0]["key"]) == ("done", "말", "c" * 40, f"gas@{ROUTE}@100.0") and last["ended"]

    a = ask(folder, fix.FixError("안 됨"))      # leaves the answer from before
    assert a.read(ROUTE)["summary"] == "6" and a.read(ROUTE)["error"] == "안 됨" and len(a.all(ROUTE)) == analysis.KEPT
    open(again.path(ROUTE), "w").close()       # a broken file is no answer
    assert again.read(ROUTE) is None


def test_the_ai_only_reads():
  seen = []
  with tempfile.TemporaryDirectory() as folder:
    ask(folder, "SUMMARY: 글", seen)
  args, = seen
  assert args[args.index("--permission-mode") + 1] == "dontAsk" and args[args.index("--tools") + 1] == "Read,Grep,Glob,Bash"
  assert args[args.index("--allowedTools") + 1:] == [f"Bash(python {fix.TOOL} look *)"]


def test_what_changed_since():
  cases.since = lambda revs: ([], {"c" * 40: 2})
  f = {"rating": {"stars": 3}, "km": 25.}
  assert analysis.older({"code": {"commit": "c" * 40}, "stars": None, "km": 20.}, f) == {"fixes": 2, "stars": True, "longer": True}
  assert analysis.older({"code": {"commit": "d" * 40}, "stars": 3, "km": 25.}, f) == {"fixes": 0, "stars": False, "longer": False}


if __name__ == "__main__":
  kept = {(m, k): getattr(m, k) for m, k in ((fix, "talk"), (fix, "claude"), (cases, "since"), (rating, "last"))}
  tests = [(name, test) for name, test in list(globals().items()) if name.startswith("test_")]
  for name, test in tests:
    test()
    for (m, k), v in kept.items():
      setattr(m, k, v)
    print("ok", name)
  assert why.Ask.dir != analysis.Ask.dir and os.path.basename(analysis.DIR) == "analysis"
  print(f"{len(tests)} passed")
