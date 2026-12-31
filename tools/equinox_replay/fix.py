"""The AI fix: Claude Code finds the cause of the chosen problems and changes the car's code, in a copy of the repository.

  1. copy     a git worktree of HEAD plus the uncommitted car code of the working folder, in the replay cache
  2. ai       claude -p in that copy. It may read and edit files there and run fixtool.py, nothing else: no network, git or comma 3 commands
  3. verify   this program itself (not the AI) runs the car's tests, compares every navigation turn before and after, and drives the chosen
              steering and pedal scenes again with both codes (rerun.py)
  4. into the car (ship.py): the changed files go into the working folder, are committed and pushed, and the comma 3 pulls them.
     By itself only when the owner asked for it and the replay could confirm everything (Job.doubts); else the owner decides.

The owner can also put a result into the working folder only, throw it away, or take it out of the car again.
"""
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time

import carcode
import cases
import causes
import drivecode
import judge
import rating
import rerun
import ship
from cases import CAR_CODE
from config import CACHE, HERE, REPO
from problems import KINDS, RULES

DIR = os.path.join(CACHE, "fix")
TOOL = os.path.join(HERE, "fixtool.py").replace("\\", "/")
COPIED = (*CAR_CODE, "common/", "docs/equinox/", ".claude/skills/equinox-auto-analyze/")       # uncommitted work the copy also gets
FORBIDDEN = ("opendbc_repo/opendbc/safety/", "panda/")
MAX_MOMENTS = 12
MAX_TURNS = 200
WATCH_S = 45.          # between two tries at the comma 3
STEPS = {"copy": "코드 복사", "base": "고치기 전 검사", "ai": "AI가 원인 분석과 수정", "verify": "고친 뒤 검사", "ready": "확인 대기", "applied": "내 코드에 적용됨",
         "push": "커밋과 푸시", "waiting": "콤마3에 넣는 중", "in_car": "콤마3에 들어감", "blocked": "콤마3에 넣지 못함", "removing": "차에서 빼는 중", "removed": "차에서 뺌",
         "none": "바꾼 것 없음", "discarded": "버림", "stopped": "멈춤", "failed": "실패"}
RUNNING = ("copy", "base", "ai", "verify", "push")
ON_THE_WAY = ("waiting", "removing")          # the comma 3 is asked again and again
SHIPPED = ("waiting", "in_car", "blocked")
FIXED = ("applied", "push", *SHIPPED)          # the working folder has the fix
WORDS = ("fixed", "unknown", "limit", *causes.WHY)      # what the AI may say of a moment it did not fix itself (cases.py)
AGAIN = "장면만 된다. rerun으로 그 장면을 고친 코드로 다시 달려 문제가 없어지는지 본다. 앞차와 모델의 계획은 로그 그대로라, 마지막 확인은 실제 주행이다."
JOB_RE = re.compile(r"\d{8}-\d{6}")
READ_ONLY = "dontAsk"          # permission mode of an AI that works in the working folder itself
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
AI_ENV = {"PYTHONDONTWRITEBYTECODE": "1", "PATH": os.path.dirname(sys.executable) + os.pathsep + os.environ.get("PATH", "")}      # `python` is this one


FixError = ship.ShipError


# *** Claude Code on this PC ***

def claude():
  """The Claude Code program, or None."""
  winget = glob.glob(os.path.join(os.getenv("LOCALAPPDATA", ""), "Microsoft/WinGet/Packages/Anthropic.ClaudeCode_*/claude.exe"))
  for path in (os.getenv("EQUINOX_CLAUDE"), shutil.which("claude"), os.path.expanduser("~/.local/bin/claude.exe"), *winget):
    if path and os.path.exists(path):
      return path
  return None


def clean_env():
  """Without the variables of a Claude session this program may have been started from: the AI fix uses the owner's own sign-in."""
  env = {k: v for k, v in os.environ.items() if not k.startswith(("CLAUDE", "ANTHROPIC_BASE_URL"))}
  env["PYTHONUTF8"] = "1"
  return env


def command(path):
  return ["cmd", "/c", path] if path.lower().endswith((".cmd", ".bat")) else [sys.executable, path] if path.endswith(".py") else [path]


def arguments(path, tools="Read,Grep,Glob,Edit,Write,Bash", commands=("look ", "test", "check", "rerun "), turns=MAX_TURNS, mode="acceptEdits"):
  """The task itself goes in through stdin. --restricted and the list of tools keep the AI to the files of the copy and to fixtool.py.
  mode: acceptEdits also lets Bash do rm, touch and sed -i in the folder. READ_ONLY refuses them (tried 2026-12-31, Claude Code 2.1.356)."""
  return [*command(path), "-p", "--output-format", "stream-json", "--verbose", "--restricted", "--strict-mcp-config", "--permission-mode", mode,
          "--permission-prompts", "none", "--max-turns", str(turns), "--tools", tools,
          "--allowedTools", *(f"Bash(python {TOOL} {k}*)" for k in commands)]


def end(process):
  """The AI and all it has started."""
  if process is not None and process.poll() is None:
    subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"], capture_output=True, check=False, creationflags=NO_WINDOW) if os.name == "nt" else process.kill()


def talk(args, text, folder, env, logs, say, started):
  """Gives the task to Claude Code, which works in the folder. logs: where its words are kept. say() hears what it does, started() gets the
  process. The last words of the AI; FixError when it did not get there."""
  result, tail = None, ""
  with open(os.path.join(logs, "ai.jsonl"), "w", encoding="utf8") as log, open(os.path.join(logs, "ai.err"), "wb") as err:
    process = subprocess.Popen(args, cwd=folder, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, creationflags=NO_WINDOW)
    started(process)
    try:
      process.stdin.write(text.encode("utf8"))
      process.stdin.close()
    except OSError:
      pass                                     # it ended at once: the exit code and ai.err say why
    for raw in process.stdout:
      line = raw.decode("utf8", "replace").strip()
      log.write(line + "\n")
      tail = line or tail
      try:
        m = json.loads(line)
      except ValueError:
        continue
      if isinstance(m, dict):
        if m.get("type") == "result":
          result = m
        for t in told(m, folder):
          say(t)
    code = process.wait()
  if result is None or result.get("is_error") or code != 0:
    why = (result or {}).get("result") or (result or {}).get("subtype")
    if not why:
      with open(os.path.join(logs, "ai.err"), encoding="utf8", errors="replace") as f:
        why = f.read()[-300:].strip() or tail[-300:]
    raise FixError(f"AI가 끝까지 일하지 못했습니다: {why}")
  return str(result.get("result") or "")


def ai_state():
  """{installed, signed_in}: what the window says when the button cannot work yet."""
  path = claude()
  if path is None:
    return {"installed": False, "signed_in": False}
  try:
    r = subprocess.run([*command(path), "auth", "status"], capture_output=True, env=clean_env(), timeout=30, check=False, creationflags=NO_WINDOW)
    return {"installed": True, "signed_in": r.returncode == 0}
  except (OSError, subprocess.TimeoutExpired):
    return {"installed": True, "signed_in": False}


# *** what the AI is told ***

def brief(moments, note, base=None):
  """The task, from the chosen moments: what is wrong, where to look, what may change, how to check. base: the code id before the change,
  for a Claude session that works in the working folder itself (the owner pastes the text there)."""
  kinds = list(dict.fromkeys(m["kind"] for m in moments))
  replayed = any(KINDS[k][2] for k in kinds)
  lines = ["너는 콤마 페달을 단 쉐보레 이퀴녹스용 FrogPilot 코드의 문제를 고친다. 아래 문제의 원인을 찾아 이 폴더의 코드를 고쳐라.",
           "실제 작업 폴더다. 이미 있는 커밋 안 된 변경은 그대로 둔다." if base else "이 폴더는 AI 수정용으로 만든 복사본이다. 고친 것은 사용자가 결과를 보고 적용할지 정한다.", "", "## 고칠 문제"]
  for k in kinds:
    title, area, replay, files = KINDS[k]
    mine = [m for m in moments if m["kind"] == k]
    lines += [f"### {title} ({area}), {len(mine)}번", f"문제로 본 기준: {RULES[k]}.", "볼 만한 파일: " + ", ".join(files),
              "재생으로 확인: " + ("된다. 고친 코드로 다시 계산할 수 있다." if replay else AGAIN if k in rerun.JUDGED else "안 된다. 로그 분석과 시험까지만 할 수 있고, 효과는 실제 주행으로만 알 수 있다.")]
    lines += [f"- 주행 {m['route'][:8]}, 시각 {m['t']:.1f}, 그 주행의 코드 {m['git']}: {m['text']}" + (" (심함)" if m.get("level", 1) > 1 else "") +
              (f" (수정 {m['fix']['commit'][:9]}이 들어간 코드인데 비슷한 장면이 또 났다)" if m.get("case") == "again" and m.get("fix") else "") +
              (" (전에는 조향 힘이 최대였는데, 지금 코드로 다시 돌리면 힘에 여유가 있는데도 남는다)" if m.get("driven") == "eased" else "") for m in mine[:MAX_MOMENTS]]
    if len(mine) > MAX_MOMENTS:
      lines.append(f"- 이 밖에 {len(mine) - MAX_MOMENTS}번 더: " + ", ".join(f"{m['route'][:8]} {m['t']:.1f}" for m in mine[MAX_MOMENTS:MAX_MOMENTS + 40]))
    lines.append("")
  commits, after = cases.since([m["git"] for m in moments])
  if commits:
    lines += ["## 이 주행들 뒤에 들어간 수정 (새것이 위)", *(f"- {c}" for c in commits)]
    lines += [f"- 주행 {r}: 위에서 {after[g]}개가 이 주행 뒤에 들어갔다." for r, g in dict.fromkeys((m["route"][:8], m["git"]) for m in moments) if g in after]
    lines += ["원인이 이 가운데 하나로 이미 고쳐졌으면 다시 고치지 말고 그 커밋을 적는다.", ""]
  lines += rating.brief([m["route"] for m in moments])
  if note:
    lines += ["## 사용자가 덧붙인 말", note, ""]
  lines += [
    "## 쓸 수 있는 명령", "분석과 확인에는 아래 명령을 쓴다." if base else "Bash로는 아래 명령만 된다. 한 번에 하나씩, `&&`나 `|`, `>` 없이 그대로 쓴다. 파일은 Read, Grep, Glob, Edit, Write로 다룬다.",
    f"- `python {TOOL} look <주행 앞 8자리> <시각> --back 20 --forward 5 --step 1 --atc` : 그때 차가 본 것과 한 것. `--atc`는 내비 회전의 신호, 상한, 안내를 차와 고친 코드로 나란히 보여 준다.",
    f"- `python {TOOL} test` : 차 코드의 시험. 이름 일부를 붙이면 그것만.",
    f"- `python {TOOL} check{' --base ' + base if base else ''}` : 모든 주행의 내비 회전을 고치기 전후로 비교한다(1~2분). 주행 앞 8자리를 붙이면 그 주행만.",
    *([f"- `python {TOOL} rerun <주행 앞 8자리> <시각>` : 그 장면을 고친 코드로 다시 달려 고치기 전과 비교한다(약 20초). 다시 도는 파일은 " + ", ".join(drivecode.FILES[:12]) + ", gm/carcontroller.py 등이다. 그 밖의 파일(planner, frogpilotPlan 등)의 변경은 여기에 나타나지 않는다."]
      if any(k in rerun.KINDS for k in kinds) else []), "",
    "## 순서", "1. look으로 문제마다 실제 원인을 확인한다. 장면은 위 기준으로 자동으로 골랐다. 기준값은 넘었지만 노면, 운전자의 뜻, 내비처럼 차 코드가 원인이 아닌 장면은 고치지 말고 그렇게 적는다. 짐작으로 고치지 않는다. 지난 주행의 문제는 그 뒤에 이미 고쳐졌을 수 있으니 지금 코드와 주석을 먼저 읽는다.",
    "2. 원인을 고친다. 한 장면에만 맞춘 예외를 넣지 않는다. 값을 바꿀 때는 한 번에 15%까지만 바꾼다.",
    "3. 고친 동작의 시험을 frogpilot/controls/tests에 추가한다. 있는 시험을 통과시키려고 시험의 기준을 바꾸지 않는다.",
    "4. test를 돌리고, " + ("check로 다른 회전이 나빠지지 않았는지 확인한다. 나빠진 회전이 있으면 다시 고친다." if replayed else "재생으로 확인할 수 없는 부분을 마지막 글에 분명히 적는다.") + (" 조향과 가감속 장면은 rerun으로 없어졌는지 확인한다." if any(k in rerun.JUDGED for k in kinds) else ""), "",
    "## 지킬 것", "- 바꿔도 되는 곳: " + ", ".join(CAR_CODE) + ". 판다 안전 코드(opendbc/safety, panda)는 건드리지 않는다.",
    "- 페달 최대 0.85, 1km/h 미만 페달 금지, 브레이크와 MAIN 일시정지 규칙은 바꾸지 않는다. 페달을 갑자기 완전히 떼는 방식은 쓰지 않는다. 항상 D로 달린다.",
    *(["- 조향 힘(최대 1)이 이미 최대인 장면은 조향 코드로 고치려 하지 않는다. 재생기가 그런 장면을 따로 빼 두지만, 남아 있으면 `force`로 적는다."] if any(k in causes.FORCE for k in kinds) else []),
    "- .claude/skills/equinox-auto-analyze/requirements.md에 사용자의 요구가 있다. 먼저 읽는다.",
    "- 커밋, 푸시, git pull, 콤마3 접속은 하지 않는다." + ("" if base else " CLAUDE.md의 세션 시작 절차도 따르지 않는다."),
    "- 근거가 부족하거나 고치면 다른 곳이 나빠지면 코드를 바꾸지 말고 이유를 적는다. 억지로 고치지 않는다.",
    "- 코드와 주석은 이 저장소의 방식대로 쓴다(들여쓰기 2칸, 영어 주석, 상수 옆에 근거가 된 주행과 시각).", "",
    "## 마지막 글", ("" if base else "맨 끝에 아래 줄들을 이 형식 그대로 쓴다. 먼저 look으로 확인한 장면마다 한 줄씩 `CAUSE: 주행 시각 = 구분 | 한 줄 이유`를 쓴다. 구분은 다음 중 하나다. "
                      "`now`: 이번 변경으로 나아진다. `fixed 커밋`: 위 목록의 그 커밋이 같은 원인을 이미 고쳤다. 차 코드가 원인이 아니거나 코드로 더 할 수 없으면 이유에 따라 넷 중 하나를 쓴다. `force`: 조향 힘이 이미 최대다. `slow`: 회전하려고 설정대로 줄이는 중에 운전자가 더 빨리 가려고 했다. "
                      "`driver`: 운전자가 계획과 다르게 가려고 했다(추월, 비켜 가기, 안내와 다른 길). `other`: 틀린 내비 안내, 노면, 잘못 기록된 값. 넷은 로그의 값으로 확인했을 때만 쓴다. "
                      "`unknown`: 원인을 모르거나, 코드가 원인인데 이번에 고치지 못했다. 확실하지 않으면 unknown으로 쓴다. 이유는 쉬운 한국어로 60자 이내로 쓴다. "
                      "예: `CAUSE: 00000044 286.5 = fixed 24c7ca53 | 10km/h 아래에서 조향을 늦게 끔`, `CAUSE: 0000004f 235.5 = force | 조향 힘이 3초 전부터 최대`. 보지 못한 장면은 쓰지 않는다. "
                      "그다음 두 줄을 쓴다. `FIXED: ` 뒤에는 이번 변경으로 실제로 나아지는 장면만 `주행 시각`으로 쉼표로 나눠 쓰고(예: `FIXED: 0000004c 1030.1, 00000048 498.8`, 없으면 `FIXED: none`), "
                      "`COMMIT: ` 뒤에는 영어 커밋 제목(70자 이내, 명령문)을 쓴다. ") + "그 앞은 한국어로 쉽고 짧게 쓴다. 제목 없이 다음 순서로: 원인, 바꾼 것, 확인한 결과(숫자), 확인하지 못한 것과 실제 주행에서 볼 점."]
  return "\n".join(lines)


# *** one job ***

class Job:
  def __init__(self, data):
    self.data = data
    self.process, self.stop_asked = None, False
    self.lock, self.deciding = threading.Lock(), threading.Lock()

  @property
  def id(self):
    return self.data["id"]

  @property
  def dir(self):
    return os.path.join(DIR, self.id)

  @property
  def tree(self):
    return os.path.join(self.dir, "tree")

  def save(self, **more):
    with self.lock:
      self.data.update(more)
      os.makedirs(self.dir, exist_ok=True)
      tmp = os.path.join(self.dir, "job.json.tmp")
      with open(tmp, "w", encoding="utf8") as f:
        json.dump(self.data, f, ensure_ascii=False)
      os.replace(tmp, os.path.join(self.dir, "job.json"))

  def say(self, text):
    with self.lock:
      self.data["log"] = [*self.data["log"], [round(time.time()), text[:400]]][-300:]

  def git(self, *args, **more):
    return subprocess.run(["git", "-C", self.tree, *args], capture_output=True, check=True, creationflags=NO_WINDOW, **more).stdout

  def run(self):
    try:
      self.make_copy()
      self.before()
      self.ask_ai()
      self.verify()
      self.by_itself()
    except FixError as e:
      self.save(step="stopped" if self.stop_asked else "failed", error=None if self.stop_asked else str(e))
    except Exception as e:
      self.save(step="stopped" if self.stop_asked else "failed", error=None if self.stop_asked else repr(e)[:400])
    finally:
      self.save(ended=time.time())
      if self.data["step"] != "ready":
        self.remove_tree()

  def by_itself(self):
    """On to the car without asking, when the owner chose that and nothing is in doubt."""
    if self.data["step"] != "ready" or not self.data.get("auto"):
      return
    if doubts := self.data["doubts"]:
      self.say("자동으로 넣지 않음: " + " / ".join(doubts))
      return
    try:
      self.to_car()
    except FixError as e:
      self.save(error=str(e))

  def step(self, name):
    if self.stop_asked:
      raise FixError("멈춤")
    self.say(STEPS[name])
    self.save(step=name, progress=None)

  def make_copy(self):
    self.step("copy")
    os.makedirs(self.dir, exist_ok=True)
    subprocess.run(["git", "-C", REPO, "worktree", "add", "--detach", self.tree, "HEAD"], capture_output=True, check=True, creationflags=NO_WINDOW)
    changed = carcode.git("diff", "--name-only", "-z", "HEAD").decode("utf8").split("\0")
    new = carcode.git("ls-files", "--others", "--exclude-standard", "-z").decode("utf8").split("\0")
    for name in (n for n in changed + new if n.startswith(COPIED)):
      source, target = os.path.join(REPO, name), os.path.join(self.tree, name)
      if os.path.isfile(source):
        os.makedirs(os.path.dirname(target), exist_ok=True)
        shutil.copy2(source, target)
      elif os.path.exists(target):
        os.remove(target)
    self.git("add", "-A")                       # the copy's own index is the state before the AI: no commit is made
    self.save(head=carcode.git("rev-parse", "HEAD").decode().strip()[:9], base=carcode.code_id(self.tree))

  def tests(self, tree=None):
    r = subprocess.run([sys.executable, os.path.join(HERE, "cartests.py"), tree or self.tree, "--json"], capture_output=True, env=clean_env(), timeout=600,
                       check=False, creationflags=NO_WINDOW)
    try:
      out = json.loads(r.stdout.decode("utf8").strip().splitlines()[-1])
    except (ValueError, IndexError):
      raise FixError("차 코드의 시험을 돌리지 못했습니다: " + r.stderr.decode("utf8", "replace")[-300:]) from None
    return {"passed": sum(x["passed"] for x in out), "failed": [f"{x['name']}: {t}" for x in out for t in x["failed"]], "skipped": [x["name"] for x in out if x["skipped"]]}

  def judge(self, tree=None):
    name, errors = judge.run_all(tree or self.tree, progress=lambda i, n: self.save(progress=[i, n]))
    if errors:
      raise FixError(f"재생 비교를 하지 못한 주행이 {len(errors)}개 있습니다. 첫 번째: {errors[0]}")
    return name

  def before(self):
    self.step("base")
    self.save(tests_before=self.tests())
    self.judge()
    self.save(scene_base=drivecode.code_id(self.tree))
    self.scenes(full=False)

  def started(self, process):
    self.process = process
    if self.stop_asked:
      self.kill()

  def ask_ai(self):
    self.step("ai")
    text = brief(self.data["moments"], self.data["note"])
    with open(os.path.join(self.dir, "brief.md"), "w", encoding="utf8") as f:
      f.write(text)
    path = claude()
    if path is None:
      raise FixError("Claude Code가 이 PC에 설치되어 있지 않습니다.")
    env = clean_env() | AI_ENV | {"EQUINOX_FIX_TREE": self.tree, "EQUINOX_FIX_BASE": self.data["base"], "EQUINOX_FIX_SCENE_BASE": self.data["scene_base"]}
    try:
      words = talk(arguments(path), text, self.tree, env, self.dir, self.say, self.started)
    except FixError:
      if not self.stop_asked:
        raise
    finally:
      self.process = None
    if self.stop_asked:
      raise FixError("멈춤")
    answer, title, fixed, said = split_answer(words)
    keys = {(m["route"][:8], round(m["t"], 1)): m["key"] for m in self.data["moments"]}
    self.save(answer=answer[:8000], title=title, causes={keys[k]: c for k, c in said.items() if k in keys}, addressed=None if fixed is None else [m["key"] for m in self.data["moments"] if (m["route"][:8], round(m["t"], 1)) in fixed])

  def changes(self):
    """[[A, M or D, path]] of what the AI changed in the copy."""
    new = [n for n in self.git("ls-files", "--others", "--exclude-standard", "-z").decode("utf8").split("\0") if n]
    if new:
      self.git("add", "-N", "--", *new)          # so that the diff shows the new files too
    parts = self.git("diff", "--name-status", "--no-renames", "-z").decode("utf8").split("\0")
    return [[a[0], b] for a, b in zip(parts[::2], parts[1::2], strict=False)]

  def verify(self):
    self.step("verify")
    files = self.changes()
    if not files:
      self.save(step="none", files=[])
      return
    outside = [n for _, n in files if not n.startswith(CAR_CODE) or n.startswith(FORBIDDEN)]
    self.save(files=files, diff=self.git("diff").decode("utf8", "replace")[:400000], outside=outside, tests=self.tests())
    after = self.judge()
    result = judge.compare(self.data["base"], after)
    self.save(after=after, compare=result, targets=self.targets(after), scenes=self.scenes(full=True))
    self.save(doubts=self.doubts())
    self.step("ready")

  def scenes(self, full):
    """The chosen steering and pedal scenes with the code in the copy now, against the code before the AI: rows of rerun.row()."""
    moments = [m for m in self.data["moments"] if m["kind"] in rerun.KINDS][:rerun.MAX_SCENES]
    if not moments:
      return []
    try:
      self.say("고른 장면을 다시 돌려 보는 중")
      after = rerun.run_all([(m, self.tree, full) for m in moments], progress=lambda i, n: self.save(progress=[i, n]))
    except rerun.Unavailable as e:
      raise FixError(str(e)) from e
    return [rerun.row(m, self.data["scene_base"], code) for m, code in zip(moments, after, strict=True)]

  def targets(self, after):
    """Each chosen moment with the changed code: fixed, still there, or not to be known on this PC."""
    out = []
    for m in self.data["moments"]:
      state, data = "drive", judge.load(m["route"], after) if KINDS[m["kind"]][2] else None
      if data and "turns" in data:
        if m["kind"] == "ghost":
          state = "still" if any(abs(t - m["t"]) < 3. for t, _ in data["ghosts"]) else "fixed"
        else:
          turn = next((q for q in data["turns"] if abs(q[0] - m["t"]) < .1), None)
          got = turn and turn[2][m["kind"]][0]
          state = {"pass": "fixed", "driver": "fixed", "fail": "still"}.get(got, "unknown")
      out.append({"key": m["key"], "state": state})
    return out

  def kill(self):
    end(self.process)

  def stop(self):
    self.stop_asked = True
    self.say("멈추는 중")
    self.kill()

  def remove_tree(self):
    if os.path.isdir(self.tree):
      subprocess.run(["git", "-C", REPO, "worktree", "remove", "--force", self.tree], capture_output=True, check=False, creationflags=NO_WINDOW)

  # *** the owner's decision ***

  def base_bytes(self, name):
    """The file as it was before the AI, or None when it is new."""
    r = subprocess.run(["git", "-C", self.tree, "show", ":" + name], capture_output=True, check=False, creationflags=NO_WINDOW)
    return r.stdout if r.returncode == 0 else None

  def apply(self):
    if self.data["step"] != "ready":
      raise FixError("적용할 결과가 없습니다.")
    if self.data["outside"]:
      raise FixError("바꾸면 안 되는 파일을 고친 결과라 적용할 수 없습니다: " + ", ".join(self.data["outside"]))
    plan = []
    for kind, name in self.data["files"]:
      target = os.path.join(REPO, name)
      now = read(target)
      before = None if kind == "A" else self.base_bytes(name)
      if not same(now, before):
        raise FixError(f"AI가 일하는 동안 {name} 파일이 바뀌어 적용하지 않았습니다. 다시 실행해 주세요.")
      plan.append((name, target, now, None if kind == "D" else read(os.path.join(self.tree, name))))
    undo = os.path.join(self.dir, "undo")
    for name, _, now, _ in plan:
      if now is not None:
        os.makedirs(os.path.dirname(os.path.join(undo, name)), exist_ok=True)
        write(os.path.join(undo, name), now)
    done = []
    try:
      for name, target, now, new in plan:
        done.append((target, now))
        write(target, new)
    except OSError as e:
      for target, now in done:
        write(target, now)
      raise FixError(f"파일을 쓰지 못해 모두 되돌렸습니다: {e}") from e
    new_dir = os.path.join(self.dir, "new")
    for name, _, _, new in plan:
      if new is not None:
        os.makedirs(os.path.dirname(os.path.join(new_dir, name)), exist_ok=True)
        write(os.path.join(new_dir, name), new)
    self.save(step="applied")
    self.remove_tree()

  # *** into the car ***

  def new_failures(self, tests):
    return [t for t in tests["failed"] if t not in self.data["tests_before"]["failed"]]

  def barriers(self):
    """Why this result must not go into the car at all."""
    d, out = self.data, []
    names = [n for _, n in d["files"]]
    if d["outside"]:
      out.append("바꾸면 안 되는 파일을 고쳤습니다")
    if self.new_failures(d["tests"]):
      out.append("차 코드 시험이 새로 실패했습니다")
    if any(x.get("crash") for x in d.get("scenes") or []):
      out.append("고친 코드가 장면을 다시 돌릴 때 오류로 멈췄습니다")
    if [n for n in names if not n.endswith((".py", ".json", ".md"))]:
      out.append("콤마3에서 새로 빌드해야 하는 파일이 있습니다")
    return out

  def doubts(self):
    """Why the owner has to look at it first. Empty: the replay has confirmed all of it."""
    d, c = self.data, self.data["compare"]
    out, states = self.barriers(), {x["state"] for x in d["targets"]}
    if "drive" in states:
      out.append("조향이나 페달처럼 실제 주행으로 확인해야 하는 문제가 있습니다")
    if any(x["state"] == "still" for x in d.get("scenes") or []):
      out.append("다시 돌려 봐도 문제가 남은 장면이 있습니다")
    if any(x["new"] for x in d.get("scenes") or []):
      out.append("다시 돌려 보니 새 문제가 생긴 장면이 있습니다")
    if states & {"still", "unknown"}:
      out.append("고른 장면이 다 해결되지 않았습니다")
    if any(q["kind"] == "worse" for q in c["turns"]):
      out.append("나빠진 회전이 있습니다")
    if c["ghosts"][1] > c["ghosts"][0]:
      out.append("헛신호가 늘었습니다")
    if c["missing"]:
      out.append("비교하지 못한 주행이 있습니다")
    if [n for _, n in d["files"] if "/tests/" not in n and n not in carcode.FILES]:
      out.append("재생기가 돌려 보지 못하는 파일을 고쳤습니다")
    if tests_cut(d["diff"]):
      out.append("원래 있던 시험의 내용을 바꾸거나 지웠습니다")
    return out

  def to_car(self):
    """Working folder, commit, push; the comma 3 follows (Jobs.watch)."""
    if not self.deciding.acquire(blocking=False):
      raise FixError("이미 넣는 중입니다.")
    try:
      self._to_car()
    finally:
      self.deciding.release()

  def _to_car(self):
    if self.data["step"] not in ("ready", "applied", "blocked"):
      raise FixError("콤마3에 넣을 결과가 없습니다.")
    if self.data["step"] == "blocked" and self.data.get("commit"):
      self.save(step="removing" if self.data.get("out") else "waiting", error=None, car=None, restarts=0)
      return
    if stop := self.barriers():
      raise FixError("콤마3에 넣을 수 없습니다: " + ", ".join(stop))
    if self.data["step"] == "ready":
      ship.in_step()
      self.apply()
    self.save(step="push", error=None)
    try:
      self.publish()
    except FixError:
      self.save(step="applied")
      raise
    except Exception as e:
      self.save(step="applied")
      raise FixError(f"커밋이나 푸시를 하지 못했습니다: {e!r}"[:300]) from e
    self.save(step="waiting", car=None)

  def publish(self):
    d = self.data
    names = [n for _, n in d["files"]]
    if d.get("commit"):                          # committed before, but the push did not get through
      if ship.on_github() == d["commit"]:
        return
      if ship.head() != d["commit"] or ship.on_github() != ship.git("rev-parse", d["commit"] + "^"):
        raise FixError("커밋한 뒤 저장소가 바뀌어 자동으로 푸시할 수 없습니다.")
      ship.push(d["commit"])
      return
    ship.in_step()
    for kind, name in d["files"]:
      mine = None if kind == "D" else read(os.path.join(self.dir, "new", name))
      if not same(read(os.path.join(REPO, name)), mine):
        raise FixError(f"적용한 뒤 {name} 파일이 또 바뀌어 커밋하지 않았습니다.")
      if not same(blob("HEAD:" + name), None if kind == "A" else read(os.path.join(self.dir, "undo", name))):
        raise FixError(f"{name}에 커밋하지 않은 다른 변경이 섞여 있어 자동으로 넣지 않았습니다. 그 변경을 먼저 커밋해 주세요.")
    self.check_clean()
    d["commit"] = ship.commit(names, self.message())
    self.save()
    ship.push(d["commit"])

  def check_clean(self):
    """The car gets HEAD and the fix, without the other uncommitted work the AI's copy had: that is what must pass."""
    tree = os.path.join(self.dir, "clean")
    ship.git("worktree", "add", "--detach", tree, "HEAD")
    try:
      for kind, name in self.data["files"]:
        write(os.path.join(tree, name), None if kind == "D" else read(os.path.join(self.dir, "new", name)))
      if failed := self.new_failures(self.tests(tree)):
        raise FixError("커밋될 코드만으로는 시험이 실패합니다. 커밋하지 않은 다른 변경이 필요한 수정일 수 있습니다: " + failed[0])
      c = judge.compare(self.data["after"], self.judge(tree))
      if any(q["kind"] == "worse" for q in c["turns"]):
        raise FixError("커밋될 코드만으로는 회전 결과가 달라집니다. 커밋하지 않은 다른 변경이 필요한 수정일 수 있습니다.")
    finally:
      ship.git("worktree", "remove", "--force", tree, check=False)

  def message(self):
    d, c = self.data, self.data["compare"]
    addressed = d.get("addressed")                                    # by the AI's own words: the others it only looked at
    moments = d["moments"] if addressed is None else [m for m in d["moments"] if m["key"] in addressed]
    kinds = list(dict.fromkeys(m["kind"] for m in moments or d["moments"]))
    states = [x["state"] for x in d["targets"] if x["key"] in {m["key"] for m in moments}]
    lines = [d.get("title") or f"Fix the Equinox replay's problem: {', '.join(kinds)}", "", "Made by the AI fix of the Equinox PC replay for:"]
    lines += [f"- {m['kind']}, drive {m['route'][:8]} at {m['t']:.1f} s" for m in moments[:MAX_MOMENTS]]
    if len(moments) > MAX_MOMENTS:
      lines.append(f"- and {len(moments) - MAX_MOMENTS} more")
    if len(moments) < len(d["moments"]):
      lines.append(f"- {len(d['moments']) - len(moments)} other chosen scenes were looked at and left as they are")
    again = [x["state"] for x in d.get("scenes") or [] if x["key"] in {m["key"] for m in moments}]
    lines += ["", *([f"Scenes driven again on the PC: {again.count('fixed')} of {len(again)} without the problem now, {again.count('still')} as before."] if again else []),
              f"Replay: {states.count('fixed')} fixed, {states.count('still')} not, {states.count('drive')} only to be seen on the road.",
              f"All {c['drives']} drives: failed turns {c['count'][0]['fail']} -> {c['count'][1]['fail']}, worse {sum(q['kind'] == 'worse' for q in c['turns'])}. "
              f"Tests: {d['tests']['passed']} pass.",
              "Not driven yet.", "", "Co-Authored-By: Claude <noreply@anthropic.com>"]
    return "\n".join(lines) + "\n"

  def pull(self):
    """One try at the comma 3."""
    word, detail = ship.pull(self.data["commit"], "1" if self.data.get("restarts", 0) < 2 else "0")
    done, wait, text = ship.ENDS[word]
    out = self.data.get("out", False)
    if word == "restart":
      self.data["restarts"] = self.data.get("restarts", 0) + 1
    step = ("removed" if out else "in_car") if done else self.data["step"] if wait else "blocked"
    self.save(step=step, car={"word": word, "text": text, "detail": detail, "time": time.time()})

  def find_in_car(self):
    """A result put into the working folder only, and committed by hand since: in the car too? Only looks, the comma 3 is not changed."""
    d = self.data
    if d["step"] != "applied" or d.get("commit"):
      return
    for kind, name in d["files"]:
      if not same(blob("HEAD:" + name), None if kind == "D" else read(os.path.join(self.dir, "new", name))):
        return
    commit = ship.git("log", "-1", "--format=%H", "--", *(n for _, n in d["files"]))
    if commit and ship.pull(commit, "look")[0] == "running":
      self.save(step="in_car", commit=commit, by_hand=True, car={"word": "running", "text": ship.ENDS["running"][2], "detail": "", "time": time.time()})

  def take_out(self):
    if self.data["step"] not in SHIPPED or not self.data.get("commit") or self.data.get("out") or self.data.get("by_hand"):
      raise FixError("차에서 뺄 수 있는 결과가 아닙니다.")
    self.save(commit=ship.revert(self.data["commit"]), step="removing", out=True, car=None, restarts=0)

  def undo(self):
    if self.data["step"] != "applied" or self.data.get("commit"):
      raise FixError("적용한 결과가 아닙니다.")
    plan = []
    for kind, name in self.data["files"]:
      target = os.path.join(REPO, name)
      if not same(read(target), None if kind == "D" else read(os.path.join(self.dir, "new", name))):
        raise FixError(f"적용한 뒤 {name} 파일이 또 바뀌어 되돌리지 않았습니다.")
      plan.append((target, None if kind == "A" else read(os.path.join(self.dir, "undo", name))))
    for target, old in plan:
      write(target, old)
    self.save(step="discarded")

  def discard(self):
    if self.data["step"] != "ready":
      raise FixError("버릴 결과가 없습니다.")
    self.save(step="discarded")
    self.remove_tree()


def read(path):
  try:
    with open(path, "rb") as f:
      return f.read()
  except FileNotFoundError:
    return None


def write(path, data):
  """data None: no such file."""
  if data is None:
    if os.path.exists(path):
      os.remove(path)
    return
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path + ".tmp", "wb") as f:
    f.write(data)
  os.replace(path + ".tmp", path)


def same(a, b):
  """Windows line ends do not count: git may change them on checkout."""
  return a == b if a is None or b is None else a.replace(b"\r\n", b"\n") == b.replace(b"\r\n", b"\n")


def split_answer(text):
  """(the text for the owner, commit title or None, {(drive, time)} the AI says it fixed or None when it did not say,
  {(drive, time): {word, commit, why}} of the moments it did not fix, with a reason of causes.WHY for the word limit)"""
  title, fixed, said, lines = None, None, {}, []
  for line in text.strip().splitlines():
    if m := re.fullmatch(r"\W*CAUSE:\W*([0-9a-f]{8})\s+(\d+(?:\.\d+)?)\s*=\s*`?(\w+)`?\s*`?([0-9a-f]{7,40})?\b`?\s*(?:\|\s*)?(.*?)[`*\s]*", line):
      route, t, word, commit, why = m.groups()
      if word in WORDS and (commit or word != "fixed"):
        reason = {"word": "limit", "reason": word} if word in causes.WHY else {"word": word}
        said[route, round(float(t), 1)] = {**reason, "commit": commit if word == "fixed" else None, "why": why.strip()[:120]}
    elif m := re.fullmatch(r"\W*(COMMIT|FIXED):\W*?\s*(.*?)[`*\s]*", line):
      if m.group(1) == "COMMIT":
        title = m.group(2)[:72] or None
      else:
        fixed = {(a, float(b)) for a, b in re.findall(r"([0-9a-f]{8})\s+(\d+(?:\.\d+)?)", m.group(2))}
    else:
      lines.append(line)
  return "\n".join(lines).strip(), title, fixed, said


def blob(name):
  r = subprocess.run(["git", "-C", REPO, "show", name], capture_output=True, check=False, creationflags=NO_WINDOW)
  return r.stdout if r.returncode == 0 else None


def tests_cut(diff):
  """Test files that were there before and lost or changed a line."""
  parts = re.split(r"^diff --git ", diff or "", flags=re.M)[1:]
  return [p.split("\n")[0] for p in parts if "/tests/" in p.split("\n")[0] and not re.search(r"^new file", p, re.M) and re.search(r"^-(?!-- )", p, re.M)]


def told(m, tree):
  """What the AI is doing, for the window: its words and the files and commands it uses."""
  if m.get("type") != "assistant":
    return
  for part in (m.get("message") or {}).get("content") or []:
    if not isinstance(part, dict):
      continue
    if part.get("type") == "text" and part.get("text", "").strip():
      yield part["text"].strip()
    elif part.get("type") == "tool_use":
      q = part.get("input") or {}
      name = str(q.get("file_path") or q.get("path") or "").replace("\\", "/").replace(tree.replace("\\", "/"), "").lstrip("/")
      cmd = str(q.get("command") or "").replace(TOOL, "").replace("python", "", 1).strip()
      yield {"Read": f"읽기: {name}", "Edit": f"고치기: {name}", "Write": f"쓰기: {name}", "Grep": f"찾기: {q.get('pattern', '')}", "Glob": f"파일 찾기: {q.get('pattern', '')}",
             "Bash": f"실행: {cmd}"}.get(part.get("name"), str(part.get("name")))


# *** all jobs ***

class Jobs:
  def __init__(self):
    self.jobs, self.lock, self.wake = {}, threading.Lock(), threading.Event()
    self.changed = lambda: None               # app.py: make the working folder's verdicts again

  def load(self):
    """The earlier jobs. One that was running when the program was closed has ended."""
    if not os.path.isdir(DIR):
      return
    for name in sorted(os.listdir(DIR)):
      if not JOB_RE.fullmatch(name):
        continue
      try:
        with open(os.path.join(DIR, name, "job.json"), encoding="utf8") as f:
          job = Job(json.load(f))
      except (OSError, ValueError):
        continue
      self.jobs[name] = job
      if job.data["step"] == "push":
        job.save(step="applied", error="프로그램이 꺼져 푸시를 마치지 못했습니다. '콤마3에 넣기'를 다시 눌러 주세요.")
      elif job.data["step"] in RUNNING:
        job.save(step="stopped", error="프로그램이 꺼져 중간에 멈췄습니다.")
        job.remove_tree()
      if job.data["step"] in ("ready", "applied") and "doubts" not in job.data:
        job.save(doubts=job.doubts())

  def watch(self):
    """Asks the comma 3 while a commit is on its way there. Goes on after the program was closed and opened again."""
    def work():
      while True:
        for job in list(self.jobs.values()):
          try:
            job.find_in_car()
          except Exception as e:
            print(f"fix {job.id}: {e!r}", file=sys.stderr)
        for job in [j for j in list(self.jobs.values()) if j.data["step"] in ON_THE_WAY]:
          try:
            job.pull()
          except Exception as e:
            job.save(car={"word": "offline", "text": repr(e)[:200], "detail": "", "time": time.time()})
        self.wake.wait(WATCH_S)
        self.wake.clear()
    threading.Thread(target=work, daemon=True).start()

  def opinions(self):
    """What the AI's results say of the moments, the oldest first: [{moment, word, commit, why, job, time, own, sure}]. fixed: by the result itself
    (own) when it is applied, on its way or in the car, or by an earlier commit. sure: the replay confirmed it. A result that was thrown
    away or taken out of the car says nothing."""
    out = []
    for job in sorted(self.jobs.values(), key=lambda j: j.id):
      d = job.data
      if d["step"] not in ("none", *FIXED) or d.get("out"):
        continue
      states, addressed, why = {x["key"]: x["state"] for x in d.get("targets") or []}, d.get("addressed"), d.get("causes") or {}
      for m in d["moments"]:
        state, said = states.get(m["key"]), why.get(m["key"])
        more = {"moment": m, "job": job.id, "time": d.get("ended") or d["began"], "own": False, "sure": False, "commit": None, "why": ""}
        if d["step"] in FIXED and (state == "fixed" or state in ("drive", "unknown") and (addressed is None or m["key"] in addressed)):
          out.append({**more, "word": "fixed", "commit": d.get("commit"), "own": True, "sure": state == "fixed"})
        elif said or d.get("causes") is None or m["key"] in states:      # else the AI did not look at it
          out.append({**more, **(said or {"word": "unknown"})})
    return out

  def running(self):
    return next((j for j in self.jobs.values() if j.data["step"] in RUNNING), None)

  def start(self, moments, note, auto=False):
    with self.lock:
      if self.running():
        raise FixError("이미 AI가 고치는 중입니다.")
      if any(j.data["step"] == "ready" for j in self.jobs.values()):
        raise FixError("앞 결과를 먼저 적용하거나 버려 주세요.")
      state = ai_state()
      if not state["installed"]:
        raise FixError("Claude Code가 이 PC에 설치되어 있지 않습니다.")
      if not state["signed_in"]:
        raise FixError("Claude Code에 로그인되어 있지 않습니다.")
      name = time.strftime("%Y%m%d-%H%M%S")
      job = Job({"id": name, "began": time.time(), "ended": None, "step": "copy", "progress": None, "error": None, "log": [], "moments": moments, "note": note, "auto": auto})
      job.save()
      self.jobs[name] = job
    def work():
      job.run()
      if job.data["step"] in FIXED:            # went on by itself: the working folder is another one now
        self.changed()
      self.wake.set()
    threading.Thread(target=work, daemon=True).start()
    return job

  def close(self):
    job = self.running()
    if job:
      job.stop()

  def list(self):
    return [{**{k: v for k, v in j.data.items() if k not in ("log", "diff")}, "steps": STEPS[j.data["step"]]} for j in sorted(self.jobs.values(), key=lambda j: j.id, reverse=True)][:20]
