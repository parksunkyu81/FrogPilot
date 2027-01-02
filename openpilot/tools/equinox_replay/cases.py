"""What became of every moment of the problem list. Only the first two are problems; the others stay in sight, set apart:

  open      nobody fixed it, or the cause is not known
  again     a similar moment, or this one, in a drive that already had the fix
  checking  driven before the fix, and too few drives since to be sure
  solved    fixed, and it did not come back in SURE_DRIVES drives and SURE_KM; or the replay confirms it
  limit     the car's code is not the cause: moment["reason"] is one of causes.WHY

The AI says for each moment it looked at what the cause is (fix.py). What it says about a fix is not taken on trust: the commit has to be in the
code of now, change the car's code and be missing in the drive. Of a moment it did not look at, the log tells the reason where it can (causes.py).
The owner can put a moment back among the problems. A moment at the limit of the steering force does not stay there for good: when the car's code
changes it is driven again (limits.py), and leaves that place when the new code makes a difference.
"""
import functools
import json
import math
import os
import re
import subprocess
import time

import carcode
import causes
import events
from config import CACHE, REPO

CAR_CODE = ("openpilot/frogpilot/", "openpilot/selfdrive/", "opendbc_repo/opendbc/car/gm/")      # an AI fix may change these and nothing else
AGAIN = os.path.join(CACHE, "fix", "again.json")
SURE_DRIVES, SURE_KM, MIN_KM = 3, 30., 1.          # a drive shorter than MIN_KM does not count as one, its way does
LIKE_KPH, LIKE_SHARE = 4., .15                     # moments of one kind this close in speed are alike
SAME_S = 5.                                        # [s] an event found by other limits since then can start a little earlier or later
COUNTED = ("again", "open")
PLACE_M = 40.                                      # [m] moments this close happened at the same place
ORDER = {"again": 0, "open": 1, "checking": 2, "solved": 3, "limit": 4}


# *** git ***

def _git(*args):
  return subprocess.run(["git", "-C", REPO, *args], capture_output=True, check=False, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))


def requirements():
  """What the owner wants of this car, as lines for the AI. It is kept in the branch in use only."""
  for branch in ("equinox-custom", "origin/equinox-custom"):
    r = _git("show", f"{branch}:.claude/skills/equinox-auto-analyze/requirements.md")
    if r.returncode == 0:
      return ["## 사용자의 요구 (equinox-custom에 적힌 것. 거기 나오는 파일 위치는 옛 브랜치의 것이다)", *(re.sub(r"^#+ ", "### ", x) for x in r.stdout.decode("utf8").strip().splitlines()), ""]
  return []


def other_branch(revs):
  """For the AI, when a drive was made before openpilot 1.0: its log has the values of other code than the one in the folder."""
  if not any(carcode.has_commit(r) and carcode.is_old(r) for r in {*revs} - {"", None}):
    return []
  return ["## 주의: 옛 브랜치로 달린 주행", "이 로그는 옛 브랜치(equinox-custom, openpilot 0.9.x)로 달린 것이고, 이 폴더의 코드는 그것을 openpilot 1.0으로 옮긴 것이다(equinox-1.0). 파일 위치, 메시지 이름, 조향 제어기(옛것은 NNFF)가 다르다. "
          "로그의 값이 이 폴더의 코드에서도 그렇게 나오는지 코드를 읽어 확인한다. 1.0에서 이미 없어진 문제면 고치지 않는다.", ""]


def head():
  return _git("rev-parse", "HEAD").stdout.decode().strip()


_has = {}


def has(rev, commit):
  """Does the code of rev have this commit? None: this PC's git does not know one of them (asked again: a git pull can bring it)."""
  if not rev or not commit:
    return None
  if (rev, commit) not in _has:
    code = _git("merge-base", "--is-ancestor", commit, rev).returncode
    if code not in (0, 1):
      return None
    _has[rev, commit] = code == 0
  return _has[rev, commit]


@functools.lru_cache(1024)
def fix_commit(commit, now):
  """{commit, date, title} of a change of the car's code that is part of now and was not taken back, else None."""
  if not commit or not has(now, commit):
    return None
  full, date, title = _git("log", "-1", "--format=%H%n%cd%n%s", "--date=format:%m-%d %H:%M", commit).stdout.decode("utf8", "replace").split("\n")[:3]
  if not _git("diff-tree", "--no-commit-id", "--name-only", "-r", full, "--", *CAR_CODE).stdout.strip():
    return None
  if _git("log", "-1", "--format=%H", "-F", f"--grep=This reverts commit {full}", f"{full}..{now}").stdout.strip():
    return None
  return {"commit": full, "date": date, "title": title}


def since(revs, count=60):
  """(the changes of the car's code after the oldest of these versions, newest first; {version: how many of them came after it})"""
  now = head()
  known = [r for r in dict.fromkeys(revs) if has(now, r)]
  after = {r: _git("log", "--format=%h %cd %s", "--date=format:%m-%d %H:%M", f"{r}..{now}", "--", *CAR_CODE).stdout.decode("utf8", "replace").splitlines() for r in known}
  return max(after.values(), key=len, default=[])[:count], {r: len(x) for r, x in after.items()}


# *** the owner's word ***

def put_back():
  """{moment: when the owner put it back among the problems}"""
  try:
    with open(AGAIN, encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


def set_back(key, on):
  data = put_back()
  data.pop(key, None)
  if on:
    data[key] = time.time()
  os.makedirs(os.path.dirname(AGAIN), exist_ok=True)
  with open(AGAIN + ".tmp", "w", encoding="utf8") as f:
    json.dump(data, f)
  os.replace(AGAIN + ".tmp", AGAIN)


# *** sorting ***

def _here(moment, by_key, by_kind):
  """The moment of the list that this earlier one is, or None."""
  if moment["key"] in by_key:
    return moment["key"]
  if moment["kind"] not in events.RULES:
    return None
  near = [m for m in by_kind.get(moment["kind"], ()) if m["route"] == moment["route"] and abs(m["t"] - moment["t"]) < SAME_S]
  return min(near, key=lambda m: abs(m["t"] - moment["t"]))["key"] if near else None


def alike(a, b):
  """Two moments of one kind that could have the same cause: about the same speed, both or neither in a turn, the same way."""
  if a.get("kph") is None or b.get("kph") is None:
    return False
  return abs(a["kph"] - b["kph"]) <= max(LIKE_KPH, LIKE_SHARE * a["kph"]) and a.get("turn") == b.get("turn") and a.get("way") == b.get("way")


def _same_place(moments):
  """m["place"]: how many drives had it here, for the moments a slower entry could help."""
  at = [m for m in moments if m.get("at")]
  for m in at:
    lat, lon = m["at"]
    near = {x["route"] for x in at if math.hypot((x["at"][0] - lat) * 111320., (x["at"][1] - lon) * 111320. * math.cos(math.radians(lat))) < PLACE_M}
    if len(near) > 1:
      m["place"] = len(near)


def sort(found, opinions, back, drives, now=None, driven=None):
  """Gives every moment of problems.collect() its case. opinions: fix.Jobs.opinions(). back: put_back(). drives: [{route, git, km}].
  driven: limits.read(), what the code of now does in the moments at the limit of the steering force.
  p["moments"] keeps what is a problem, p["aside"] has the rest."""
  now = now or head()
  by_kind = {p["id"]: p["moments"] for p in found}
  by_key = {m["key"]: m for p in found for m in p["moments"]}
  said, gone, owner = {}, {}, {}
  for key, when in back.items():
    kind, _, rest = key.partition("@")
    route, _, t = rest.rpartition("@")
    if here := _here({"key": key, "kind": kind, "route": route, "t": float(t)}, by_key, by_kind):
      owner[here] = max(when, owner.get(here, 0.))
  for o in opinions:                               # the oldest first
    key = _here(o["moment"], by_key, by_kind)
    if key is None:
      if o["word"] == "fixed" and o["sure"]:       # the replay confirms it: the moment is no longer in the list
        gone[o["moment"]["key"]] = o
      continue
    if o["time"] <= owner.get(key, 0.):
      continue
    if o["word"] != "unknown" or said.get(key, {}).get("word", "unknown") == "unknown":       # only having looked takes nothing back
      said[key] = o

  # 1. what was said about the moment itself
  fixes = {}
  for p in found:
    for m in p["moments"]:
      o = said.get(m["key"])
      m["case"], m["why"] = "open", (o or {}).get("why") or ""
      if m["key"] in owner and o is None:
        m["back"] = True
      if m.get("cause") and m["key"] not in owner and (o is None or o["word"] == "unknown" and not o["why"]):      # the AI said nothing of this one
        m["case"], (m["reason"], m["why"]), m["by"] = "limit", m["cause"], "log"
        continue
      if o is None:
        continue
      m["job"] = o["job"]
      if o["word"] == "limit":
        m["case"], m["by"] = "limit", "ai"
        m["reason"] = o.get("reason") or (m["cause"][0] if m.get("cause") else causes.of_words(p["id"], m["why"]))
      elif o["word"] == "unknown":
        m["looked"] = True
      elif p["replay"]:                            # what the replay says counts more than any word
        m["looked"] = True
        if o["sure"]:
          m["case"] = "again"
          m["note"] = "고친 뒤 재생에서 해결됐는데, 지금 코드에서 다시 불합격입니다"
      elif o["commit"] is None:
        if o["own"]:
          m["case"], m["note"] = "checking", "내 코드에만 적용했고 아직 커밋하지 않았습니다"
      else:
        fix, drove = fix_commit(o["commit"], now), has(m["git"], o["commit"])
        if fix is None or drove is None:
          m["looked"] = True
          m["note"] = "이미 고쳤다는 커밋을 지금 코드에서 확인하지 못했습니다" if fix is None else "이 주행의 코드를 이 PC의 git에서 찾지 못했습니다"
        elif drove:
          m["case"], m["fix"], m["note"] = "again", fix, "이 수정이 들어간 코드로 달렸는데 또 났습니다"
        else:
          m["case"], m["fix"] = "checking", fix
          fixes[m["key"]] = fix

  # the code of now makes a difference to a moment that was at the limit
  _same_place([m for p in found for m in p["moments"] if m.get("reason") == "force"])
  for p in found:
    for m in p["moments"]:
      r = (driven or {}).get(m["key"]) if m.get("reason") == "force" else None
      if r is None or r["since"] <= said.get(m["key"], {}).get("time", 0.):
        continue
      m["driven"] = r["state"]
      if r["state"] == "gone":
        m["case"], m["note"] = "checking", f"조향 힘 한계였는데 지금 코드로 다시 돌리면 없어집니다. 실제 주행에서 확인해야 합니다. {r['text']}"
      elif r["state"] == "eased":
        m["case"], m["note"] = "open", f"조향 힘 한계였는데 지금 코드로 다시 돌리면 힘에 여유가 있습니다. 그래도 문제가 남아 목록으로 되돌렸습니다. {r['text']}"

  # 2. a moment nobody has looked at, like a fixed one, in a drive that had the fix
  came_back = {}
  for p in found:
    fixed = [m for m in p["moments"] if m["key"] in fixes]
    for m in p["moments"]:
      if m["case"] != "open" or m["key"] in said or m.get("back") or m.get("driven"):
        continue
      for f in fixed:
        if alike(f, m) and has(m["git"], fixes[f["key"]]["commit"]):
          came_back[f["key"]] = came_back.get(f["key"], 0) + 1
          m["case"], m["fix"], m["note"] = "again", fixes[f["key"]], "비슷한 장면을 고친 코드로 달렸는데 또 났습니다"

  # 3. long enough without it?
  for p in found:
    for m in p["moments"]:
      if m["key"] not in fixes:
        continue
      # the same thing was fixed once more later: only the drives since then count
      later = [fixes[x["key"]] for x in p["moments"] if x["key"] in fixes and alike(m, x) and has(x["git"], m["fix"]["commit"])]
      for fix in later:
        if has(fix["commit"], m["fix"]["commit"]):
          m["fix"] = fix
      after = [d for d in drives if has(d["git"], m["fix"]["commit"])]
      n, km, times = sum(d["km"] >= MIN_KM for d in after), sum(max(0., d["km"]) for d in after), came_back.get(m["key"], 0)
      m["since"] = {"drives": n, "km": round(km, 1), "again": times}
      if times:
        m["note"] = f"수정 뒤 {n}개 주행 {km:.0f}km에서 비슷한 장면이 {times}번 또 났습니다"
      elif p["id"] == "mark":                      # no rule can tell whether it came back
        m["note"] = f"수정 뒤 {n}개 주행 {km:.0f}km. 나아졌는지는 직접 느껴 봐야 합니다"
      elif n >= SURE_DRIVES and km >= SURE_KM:
        m["case"], m["note"] = "solved", f"수정 뒤 {n}개 주행 {km:.0f}km 동안 다시 나지 않았습니다"
      else:
        m["note"] = f"수정 뒤 {n}개 주행 {km:.0f}km" + (" 동안 다시 나지 않음" if n else "") + f". {SURE_DRIVES}개 주행, {SURE_KM:.0f}km를 채우면 해결됨으로 넘어갑니다"

  for key, o in gone.items():
    p = next((p for p in found if p["id"] == o["moment"]["kind"]), None)
    if p is not None:
      p["moments"].append({**o["moment"], "case": "solved", "job": o["job"], "sure": True, "fix": fix_commit(o["commit"], now), "note": "지금 코드로 재생해 해결을 확인했습니다"})
  for p in found:
    p["aside"] = sorted((m for m in p["moments"] if m["case"] not in COUNTED), key=lambda m: ORDER[m["case"]])
    p["moments"] = sorted((m for m in p["moments"] if m["case"] in COUNTED), key=lambda m: ORDER[m["case"]])
    p["worst"] = sum(m["level"] > 1 for m in p["moments"])
    p["drives"] = len({m["route"] for m in p["moments"]})
  return found
