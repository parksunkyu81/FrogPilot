"""One whole drive: the indicators the AI goes by, what it wrote about the drive, and what of that an AI fix can take on.

  facts()  the indicators, from what the replay has worked out already: the score, the problems with their cases, the presses of the pedals
           and the wheel, the driver's stars. The window shows the same numbers that brief() gives to the AI.
  Ask      the AI looks at the drive when the owner clicks, never by itself. It only reads (why.Ask). Its answer stays in the cache with the
           time and the code it looked at.
  today()  the findings of an answer with the scenes they name as they are now: only a scene that is a problem in the list can go on to an
           AI fix (fix.py), so a low rating alone changes no code.
  worth()  which of them the window shows: only what can be changed and should help. Of the 6 findings of drive 0000006d four said themselves
           that there is nothing to change, and the fix of one of these changed nothing (2027-01-01).

  python analysis.py 0000004c        the text the AI would get
"""
import os
import re
import sys
import time

import numpy as np

import cases
import causes
import fix
import rating
import score
import why
from config import CACHE
from drive import Drive, available
from problems import KINDS, RULES

DIR = os.path.join(CACHE, "analysis")
KEPT = 5                       # answers of one drive
MAX_TURNS = 150                # of the AI
MAX_FINDINGS = 6
MAX_LISTED = 60                # scenes in the text to the AI
NEAR_S = 1.                    # [s] the AI may round the time of a scene
HANDS = ("brake", "gas", "launch", "steer", "curve")      # of rating.INDICATORS: what the driver did himself
DOABLE = ("code", "setting")     # of why.SOURCES: what the owner or an AI fix can change
NOTHING = re.compile(r"고칠 것(은|이)?\s*없|지금은[^.]{0,30}(고치|바꾸)지 않")      # a FIX that says to change nothing
NO_GAIN = re.compile(r"\W*(없음|없다|모름|알 수 없)")
CASES = {"open": "남은 문제", "again": "다시 발생", "checking": "수정됨, 확인 중", "solved": "해결됨", "limit": "코드로 못 고침", "gone": "지금은 문제 목록에 없음"}


# *** the indicators ***

def usual(r, results):
  """({metric: median of the drives in like traffic}, how many)"""
  if not r.get("metrics"):
    return {}, 0
  like = [o for o in results if o["route"] != r["route"] and o.get("metrics") and o["km"] >= rating.MIN_KM
          and 1 / rating.NEAR <= max(o["speed"], 1.) / max(r["speed"], 1.) <= rating.NEAR]
  if len(like) < rating.FEW:
    return {}, 0
  known = {k: [o["metrics"][k] for o in like if k in o["metrics"]] for k in score.METRICS}
  return {k: round(float(np.median(x)), 3) for k, x in known.items() if len(x) >= rating.FEW}, len(like)


def facts(r, results, found, rated=None, hands=None):
  """r: the drive, one of results (score.score_all()). found: cases.sort(). rated: its entry in rating.last(). hands: what rating.measure() counted."""
  mid, like = usual(r, results)
  metrics = r.get("metrics") or {}
  problems = []
  for p in found:
    mine = [{k: m.get(k) for k in ("key", "t", "from", "to", "text", "level", "case", "reason", "why", "looked")} | {"kind": p["id"]}
            for m in (*p["moments"], *p["aside"]) if m["route"] == r["route"]]
    if mine:
      left = [m for m in mine if m["case"] in cases.COUNTED]
      problems.append({"id": p["id"], "title": p["title"], "area": p["area"], "left": len(left), "worst": sum(m["level"] > 1 for m in left),
                       "aside": {k: n for k in ("checking", "solved") if (n := sum(m["case"] == k for m in mine))},
                       "reasons": {k: n for k in causes.WHY if (n := sum(m["case"] == "limit" and m["reason"] == k for m in mine))},
                       "moments": sorted(mine, key=lambda m: m["t"])})
  problems.sort(key=lambda p: (p["id"] != "mark" or not p["left"], -p["worst"], -p["left"]))
  return {
    "route": r["route"], "label": r["label"], "start": r["start"], "t0": r.get("t0"), "km": r["km"], "minutes": r.get("minutes"), "speed": r.get("speed"), "git": r["git"],
    "total": r["total"], "margin": r.get("margin"),
    "parts": [{"id": k, "name": name, **(r.get("parts") or {}).get(k, {"points": None, "weight": None})} for k, (name, _, _) in score.PARTS.items()],
    "metrics": [{"id": k, "name": name + (" (비율)" if k == "harsh" else ""), "unit": unit, "value": metrics[k], "usual": mid.get(k)} for k, (unit, name) in score.METRICS.items() if k in metrics],
    "like": like,
    "lost": [{"t": s["t"], "points": s["points"], "why": s["why"]} for s in r.get("scenes") or []],
    "problems": problems,
    "hands": [{"id": k, "name": rating.INDICATORS[k][0], "count": hands[k]} for k in HANDS if k in hands] if hands else [],
    "rating": rated,
  }


def scenes_of(f):
  return [m for p in f["problems"] for m in p["moments"]]


def told_before(f, asking):
  """What the AI said about single scenes of the drive (why.py), as far as it was asked."""
  title = {p["id"]: p["title"] for p in f["problems"]}
  return [{"key": m["key"], "kind": m["kind"], "title": title[m["kind"]], "t": m["t"], "text": m["text"], **{k: a.get(k) or "" for k in ("source", "sure", "cause", "fix", "note")}}
          for m in scenes_of(f) if (a := asking.kept(m["key"]))]


# *** what the AI is told ***

def brief(f, note, before=(), params=None):
  """The question about the drive. before: told_before(). params: the settings of that drive."""
  name, scenes = f["route"][:8], scenes_of(f)
  left = [m for m in scenes if m["case"] in cases.COUNTED]
  title = {p["id"]: p["title"] for p in f["problems"]}
  number = lambda x: "없음" if x is None else f"{x:g}"
  commits, after = cases.since([f["git"]])
  lines = ["너는 콤마 페달을 단 쉐보레 이퀴녹스용 FrogPilot 주행 기록을 분석한다. 아래 주행 하나를 전체로 보고, 무엇이 좋았고 무엇이 문제였는지, 원인과 개선할 점을 찾아라. 코드는 고치지 않는다. 읽고 분석만 한다.", "",
           "## 주행", f"주행 {name}, {f['km']:.1f}km" + (f", {f['minutes']:.0f}분, 평균 {f['speed']:.0f}km/h" if f["minutes"] else "") + f", 그 주행의 코드 {f['git']}",
           "사용자가 묻거나 덧붙인 말: " + (note or "없음"), "",
           "## 지표", "종합 점수: " + (f"{f['total']:.0f}점 (평소 70점)" if f["total"] is not None else "2km보다 짧아 점수가 없다")]
  if f["total"] is not None:
    lines += ["항목별: " + ", ".join(f"{p['name']} {p['points']:.0f}점(비중 {p['weight']:.0f}%)" for p in f["parts"] if p["points"] is not None)]
  if f["metrics"]:
    lines += [f"세부 값 (괄호는 비슷한 속도의 주행 {f['like']}개의 가운데 값): " + ", ".join(f"{m['name']} {m['value']:g}{m['unit']}({number(m['usual'])})" for m in f["metrics"])]
  if f["hands"]:
    lines += ["운전자가 직접 조작: " + ", ".join(f"{h['name']} {h['count']}번" for h in f["hands"])]
  if f["lost"]:
    lines += ["점수가 많이 깎인 곳 (평소와 비교한 값이라 문제가 아닐 수 있다): " + ", ".join(f"{s['t']:.1f} {'/'.join(s['why'])} -{s['points']:.1f}" for s in f["lost"])]
  lines += ["", "## 문제 장면 (정해진 기준값을 넘은 곳. 종류, 시각, 내용)"]
  for p in f["problems"]:
    mine = [m for m in left if m["kind"] == p["id"]]
    aside = [f"{CASES[k]} {n}번" for k, n in p["aside"].items()] + [f"{causes.WHY[k][0]} {n}번" for k, n in p["reasons"].items()]
    lines += [f"### {p['id']}: {p['title']}, 남은 문제 {p['left']}번" + (f" (따로 뺀 것: {', '.join(aside)})" if aside else ""), f"기준: {RULES[p['id']]}. 볼 만한 파일: {', '.join(KINDS[p['id']][3])}"]
    lines += [f"- {m['kind']} {m['t']:.1f}: {m['text']}" + (" (심함)" if m["level"] > 1 else "") + (" (고친 코드인데 또 남)" if m["case"] == "again" else "") +
              (f" (AI가 봤지만 고치지 못함: {m['why']})" if m["looked"] and m["why"] else "") for m in mine[:MAX_LISTED // 4]]
    if len(mine) > MAX_LISTED // 4:
      lines += ["- 이 밖에: " + ", ".join(f"{m['t']:.1f}" for m in mine[MAX_LISTED // 4:MAX_LISTED])]
  if not f["problems"]:
    lines += ["기준값을 넘은 장면이 없다."]
  lines += [""]
  if before:
    lines += ["## 전에 장면 하나씩 본 AI의 답 (맞는지 확인하고 쓴다)", *(f"- {b['kind']} {b['t']:.1f}: {b['cause'][:300]}" for b in before), ""]
  lines += rating.brief([f["route"]], {f["route"]: f["rating"]} | {k: v for k, v in rating.last().items() if k != f["route"]} if f["rating"] else {})
  if params:
    lines += ["## 그 주행의 설정", ", ".join(f"{k}={v[:60]}" for k, v in sorted(params.items()) if k.startswith("Equinox")), ""]
  if commits:
    lines += [f"## 이 주행 뒤에 들어간 수정 {after.get(f['git'], len(commits))}개 (새것이 위)", *(f"- {c}" for c in commits[:40]), "원인이 이 가운데 하나로 이미 고쳐졌으면 그 커밋을 적는다.", ""]
  lines += [
    "## 쓸 수 있는 명령", "Bash로는 아래 명령만 된다. `&&`나 `|`, `>` 없이 그대로 쓴다. 파일은 Read, Grep, Glob으로 읽는다. 파일을 고치거나 만들 수 없다.",
    f"- `python {fix.TOOL} look {name} <시각> --back 20 --forward 5 --step 1 --atc` : 그때 차가 본 것과 한 것. `--step 0.2`로 자세히 볼 수 있다. `--atc`는 내비 회전의 신호, 상한, 안내.", "",
    "## 순서", "1. 지표에서 평소보다 나쁜 것과, 여러 번 나오거나 심한 문제를 고른다. 운전자가 직접 표시한 장면과 사용자가 묻는 것이 먼저다. 2. 고른 문제마다 대표 장면 2~3개를 look으로 본다. 장면을 모두 볼 필요는 없다. "
    "3. 그 값을 만든 코드를 찾아 읽고(차 코드는 frogpilot/, selfdrive/controls/, opendbc_repo/opendbc/car/gm/) 로그의 값과 맞는지 확인한다. "
    "4. 고칠 방법을 정하고, 그 방법이면 그 장면의 값이 어떻게 달라지는지 로그의 값으로 계산해 본다. 다른 장면이 나빠지지 않는지도 본다.", "",
    "## 지킬 것", "- 해결책도 이 규칙 안에서 제안한다: 페달 최대 0.85, 1km/h 미만 페달 금지, 브레이크와 MAIN 일시정지 규칙은 그대로, 페달을 갑자기 완전히 떼지 않음, 항상 D로 달림, 판다 안전 코드는 건드리지 않음. 이 차는 브레이크를 스스로 밟지 못한다.",
    "- .claude/skills/equinox-auto-analyze/requirements.md에 사용자의 요구가 있다.", "- git, 콤마3 접속은 하지 않는다. CLAUDE.md의 세션 시작 절차도 따르지 않는다.",
    "- 점수나 별점이 낮다는 것만으로 고칠 것을 만들지 않는다. 로그의 장면으로 확인한 것만 쓴다. 문제가 없으면 없다고 쓴다.",
    "- 확인한 것과 짐작을 나눠 쓴다. 근거가 부족하면 SURE를 low로 쓴다.", "- 다닌 곳의 이름이나 좌표는 쓰지 않는다.", "",
    "## 마지막 글", "한국어로 쉽고 짧게, 아래 이름표를 줄 맨 앞에 그대로 써서 이 순서로만 쓴다. 다른 글은 쓰지 않는다.",
    "SUMMARY: 이 주행이 어땠는지. 좋았던 것과 문제를 세 문장 이내로",
    *(["ANSWER: 사용자가 묻거나 덧붙인 말에 대한 답"] if note else []),
    f"그다음 지금 고치면 확실히 나아질 것만 아래를 한 묶음씩, 중요한 것부터 {MAX_FINDINGS}개까지. 묶음은 그대로 수정 작업으로 넘어간다. 원인이 같은 장면은 한 묶음으로 모은다.",
    "다음을 모두 만족할 때만 묶음을 쓴다: 원인을 로그와 코드로 확인했다. 원인이 차 코드나 설정이다. 위 규칙 안에서 바꿀 곳과 방법이 정해져 있다. 나아지는 정도를 로그의 값으로 말할 수 있다.",
    "다음은 묶음으로 쓰지 않는다: 차의 한계, 내비나 노면, 모델이 잘못 본 것, 운전자의 뜻, 원인을 모르는 것, '되풀이되면 그때 고친다'처럼 지금은 바꾸지 않을 것. 중요하면 SUMMARY에 한 마디만 쓴다. "
    "'AI가 봤지만 고치지 못함'이라고 적힌 장면은 그때와 다른 방법과 새 근거가 있을 때만 쓴다. 하나도 없으면 묶음을 쓰지 않는다. 없는 것이 정상일 때가 많으니 억지로 만들지 않는다.",
    "FINDING: 한 줄 제목",
    "SOURCE: code(차 코드)나 setting(설정이 취향과 다름) 중 하나",
    "SURE: 원인과 효과가 모두 확실한 정도. high, middle, low 중 하나. low는 화면에 나오지 않는다", "SCENES: 이 원인에 해당하는 위 목록의 장면을 `종류 시각`으로 쉼표로 나눠 쓴다. 예: `gas 1030.6, gas 1212.0`. 원인이 같다고 확인했거나 그렇게 볼 근거가 있는 것만",
    "CAUSE: 원인. 두 문장 이내", "PROOF: 근거가 된 로그의 값과 시각, 코드의 파일과 줄. 네 줄 이내",
    "FIX: 개선할 방법. 코드면 파일과 함수, 설정이면 이름과 값",
    "GAIN: 고치면 그 장면에서 무엇이 얼마나 나아지는지. 로그의 값으로 계산한 숫자를 넣어 한 문장", "CHECK: 고친 뒤 재생기나 다음 주행에서 무엇을 보면 되는지. 한 문장"]
  return "\n".join(lines)


# *** what the AI answered ***

def scene(kind, t, moments):
  """The moment of the drive the AI means, or None."""
  near = [m for m in moments if (m["kind"] == kind or kind not in KINDS) and abs(m["t"] - t) <= NEAR_S]
  return min(near, key=lambda m: abs(m["t"] - t), default=None)


def named(text, moments):
  """`gas 1030.6, 1212.0` -> [{key, kind, t, text}], each once. A time that is no scene of the list has no key: it can be watched, not fixed."""
  out, kind = [], None
  for word, t in re.findall(r"([a-z]+)?[\s:@]*(\d+(?:\.\d+)?)", text):
    kind = word if word in KINDS else kind
    m = scene(kind, float(t), moments)
    s = {"key": m["key"], "kind": m["kind"], "t": m["t"], "text": m["text"]} if m else {"key": None, "kind": kind, "t": float(t), "text": ""}
    if s not in out:
      out.append(s)
  return out


def split(text, moments):
  """{summary, reply, findings: [{title, source, sure, cause, proof, fix, gain, check, scenes}]}. Without the labels all of it is the summary."""
  head, *blocks = re.split(r"^\W*FINDING\W*?:(?:\*\*)?", text.strip(), flags=re.M)
  parts, now = {"SUMMARY": [], "ANSWER": []}, "SUMMARY"
  for line in head.splitlines():
    if k := re.match(r"\W*(SUMMARY|ANSWER)\W*?:(?:\*\*)?\s*(.*)", line):
      now, line = k.groups()
    parts[now].append(line)
  findings = []
  for b in blocks[:MAX_FINDINGS]:
    title, _, rest = b.partition("\n")
    label = re.compile(r"^\W*SCENES\W*?:(.*)$", re.M)
    at = label.search(rest)
    findings.append({"title": title.strip(" *`#")[:120], "gain": "", **why.split(label.sub("", rest)), "scenes": named(at.group(1), moments) if at else []})
  return {"summary": "\n".join(parts["SUMMARY"]).strip()[:4000], "reply": "\n".join(parts["ANSWER"]).strip()[:4000], "findings": findings}


def code_now():
  """What the AI reads: {commit, dirty}. dirty: the car's code in the working folder has changes without a commit."""
  return {"commit": cases.head(), "dirty": bool(cases._git("status", "--porcelain", "--", *cases.CAR_CODE).stdout.strip())}


class Ask(why.Ask):
  """The question about a drive, one at a time. m: {"key": the route, "facts", "before"}. The last answers are kept, the newest first."""
  dir, turns, first = DIR, MAX_TURNS, "주행의 로그와 지표를 모으는 중"
  taken = "다른 주행을 분석하는 중입니다. 끝난 뒤 다시 눌러 주세요."

  def __init__(self, changed=lambda: None):
    super().__init__()
    self.changed = changed                     # app.py: the list of drives shows which have an answer

  def question(self, m, note, others):
    f = m["facts"]
    self.now.update(code=code_now(), km=f["km"], stars=f["rating"] and f["rating"]["stars"], total=f["total"])
    return brief(f, note, m["before"], Drive(f["route"], available()[f["route"]]).params)

  def answer(self, text, m, others):
    return split(text, scenes_of(m["facts"]))

  def all(self, route):
    got = super().kept(route)
    return got["answers"] if isinstance(got, dict) and isinstance(got.get("answers"), list) else []

  def kept(self, route):
    return next(iter(self.all(route)), None)

  def keep(self, job):
    self.write(job["key"], {"answers": [job, *self.all(job["key"])][:KEPT]})
    self.changed()

  def has(self, route):
    return os.path.exists(self.path(route))


# *** an answer, as things are now ***

def today(answer, found):
  """The answer with the case each of its scenes has now. found: cases.sort(). tried: an AI fix has looked at the scene since, in vain."""
  asked = time.strftime("%Y%m%d-%H%M%S", time.localtime(answer.get("ended") or 0.))       # like the id of a fix (fix.Jobs.start)
  by_kind = {p["id"]: [*p["moments"], *p["aside"]] for p in found}
  by_key = {m["key"]: m for p in by_kind.values() for m in p}
  def one(s):
    key = s["key"] and cases._here({"key": s["key"], "kind": s["kind"], "route": answer["key"], "t": s["t"]}, by_key, by_kind)
    m = by_key.get(key)
    state = m["case"] if m else "gone" if s["key"] else None
    return s | ({"key": key, "from": m["from"], "to": m["to"]} if m else {}) | {
      "case": state, "open": state in cases.COUNTED, "tried": bool(m and m.get("looked") and (m.get("job") or "") > asked), "word": causes.WHY[m["reason"]][0] if state == "limit" and m.get("reason") in causes.WHY else CASES.get(state, "")}
  return answer | {"findings": [x | {"scenes": [one(s) for s in x["scenes"]]} for x in answer.get("findings") or []]}


def worth(x):
  """Should the window show this finding of today()? Only when something can be changed now and the AI is fairly sure that it helps."""
  if x["source"] not in DOABLE or x["sure"] == "low" or NOTHING.search(x.get("fix") or "") or not x.get("fix"):
    return False
  if "gain" in x and (not x["gain"] or NO_GAIN.match(x["gain"])):      # an answer from before 2027-01-01 has no gain
    return False
  return any(s["open"] and not s["tried"] for s in x["scenes"])


def shown(answer, found):
  """today() with only the findings that are worth a change. The file in the cache keeps all of them."""
  now = today(answer, found)
  return now | {"findings": [x for x in now["findings"] if worth(x)]}


def older(answer, f):
  """What has changed since the answer: {fixes: changes of the car's code since then, stars, longer}"""
  code = answer.get("code") or {}
  _, after = cases.since([code.get("commit")])
  stars = f["rating"] and f["rating"]["stars"]
  return {"fixes": after.get(code.get("commit"), 0), "stars": stars != answer.get("stars"), "longer": f["km"] > (answer.get("km") or 0.) + .2}


def main():
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  import judge
  import limits
  import problems
  results = score.score_all()
  r = next(x for x in results if x["route"].startswith(sys.argv[1]))
  atc = {k: a for k, s in available().items() if judge.ready(k, s) and (a := judge.summary(k, s))}
  jobs = fix.Jobs()
  jobs.load()
  drives = [{"route": x["route"], "git": x.get("git"), "km": x["km"]} for x in results]
  found = cases.sort(problems.collect(results, atc, every=True), jobs.opinions(), cases.put_back(), drives, driven=limits.read())
  segments = available()[r["route"]]
  f = facts(r, results, found, rating.last().get(r["route"]), rating._job((r["route"], segments, r.get("events") or []))[1])
  print(brief(f, " ".join(sys.argv[2:]), told_before(f, why.Ask()), Drive(r["route"], segments).params))


if __name__ == "__main__":
  main()
