"""The AI fix: Claude Code finds the cause of the chosen problems and changes the car's code, in a copy of the repository.

  1. copy     a git worktree of HEAD plus the uncommitted car code of the working folder, in the replay cache
  2. ai       claude -p in that copy. It may read and edit files there and run fixtool.py, nothing else: no network, git or comma 3 commands
  3. verify   this program itself (not the AI) runs the car's tests and compares every navigation turn before and after
  4. the owner reads the result and puts it into the working folder, or throws it away

Nothing is committed or pushed here. Applying copies the changed files into the working folder, and can be taken back.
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
import judge
from config import CACHE, HERE, REPO
from problems import KINDS

DIR = os.path.join(CACHE, "fix")
TOOL = os.path.join(HERE, "fixtool.py").replace("\\", "/")
CAR_CODE = ("frogpilot/", "selfdrive/", "opendbc_repo/opendbc/car/gm/")      # an AI fix may change these and nothing else
COPIED = (*CAR_CODE, "common/", "docs/equinox/", ".claude/skills/equinox-auto-analyze/")       # uncommitted work the copy also gets
FORBIDDEN = ("opendbc_repo/opendbc/safety/", "panda/")
MAX_MOMENTS = 12
MAX_TURNS = 200
STEPS = {"copy": "코드 복사", "base": "고치기 전 검사", "ai": "AI가 원인 분석과 수정", "verify": "고친 뒤 검사", "ready": "확인 대기", "applied": "내 코드에 적용됨",
         "none": "바꾼 것 없음", "discarded": "버림", "stopped": "멈춤", "failed": "실패"}
RUNNING = ("copy", "base", "ai", "verify")
JOB_RE = re.compile(r"\d{8}-\d{6}")
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)


class FixError(Exception):
  """Shown to the owner as it is."""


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


def arguments(path):
  """The task itself goes in through stdin. --restricted and the list of tools keep the AI to the files of the copy and to fixtool.py."""
  return [*command(path), "-p", "--output-format", "stream-json", "--verbose", "--restricted", "--strict-mcp-config", "--permission-mode", "acceptEdits",
          "--permission-prompts", "none", "--max-turns", str(MAX_TURNS), "--tools", "Read,Grep,Glob,Edit,Write,Bash",
          "--allowedTools", *(f"Bash(python {TOOL} {k}*)" for k in ("look ", "test", "check"))]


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
    lines += [f"### {title} ({area}), {len(mine)}번", "볼 만한 파일: " + ", ".join(files),
              "재생으로 확인: " + ("된다. 고친 코드로 다시 계산할 수 있다." if replay else "안 된다. 로그 분석과 시험까지만 할 수 있고, 효과는 실제 주행으로만 알 수 있다.")]
    lines += [f"- 주행 {m['route'][:8]}, 시각 {m['t']:.1f}, 그 주행의 코드 {m['git']}: {m['text']}" + (f" (-{m['points']:.1f}점)" if m["points"] else "") for m in mine[:MAX_MOMENTS]]
    if len(mine) > MAX_MOMENTS:
      lines.append(f"- 이 밖에 {len(mine) - MAX_MOMENTS}번 더")
    lines.append("")
  if note:
    lines += ["## 사용자가 덧붙인 말", note, ""]
  lines += [
    "## 쓸 수 있는 명령", "분석과 확인에는 아래 명령을 쓴다." if base else "Bash로는 아래 명령만 된다. 한 번에 하나씩, `&&`나 `|`, `>` 없이 그대로 쓴다. 파일은 Read, Grep, Glob, Edit, Write로 다룬다.",
    f"- `python {TOOL} look <주행 앞 8자리> <시각> --back 20 --forward 5 --step 1 --atc` : 그때 차가 본 것과 한 것. `--atc`는 내비 회전의 신호, 상한, 안내를 차와 고친 코드로 나란히 보여 준다.",
    f"- `python {TOOL} test` : 차 코드의 시험. 이름 일부를 붙이면 그것만.",
    f"- `python {TOOL} check{' --base ' + base if base else ''}` : 모든 주행의 내비 회전을 고치기 전후로 비교한다(1~2분). 주행 앞 8자리를 붙이면 그 주행만.", "",
    "## 순서", "1. look으로 문제마다 실제 원인을 확인한다. 짐작으로 고치지 않는다. 지난 주행의 문제는 그 뒤에 이미 고쳐졌을 수 있으니 지금 코드와 주석을 먼저 읽는다.",
    "2. 원인을 고친다. 한 장면에만 맞춘 예외를 넣지 않는다. 값을 바꿀 때는 한 번에 15%까지만 바꾼다.",
    "3. 고친 동작의 시험을 frogpilot/controls/tests에 추가한다. 있는 시험을 통과시키려고 시험의 기준을 바꾸지 않는다.",
    "4. test를 돌리고, " + ("check로 다른 회전이 나빠지지 않았는지 확인한다. 나빠진 회전이 있으면 다시 고친다." if replayed else "재생으로 확인할 수 없는 부분을 마지막 글에 분명히 적는다."), "",
    "## 지킬 것", "- 바꿔도 되는 곳: " + ", ".join(CAR_CODE) + ". 판다 안전 코드(opendbc/safety, panda)는 건드리지 않는다.",
    "- 페달 최대 0.85, 1km/h 미만 페달 금지, 브레이크와 MAIN 일시정지 규칙은 바꾸지 않는다. 페달을 갑자기 완전히 떼는 방식은 쓰지 않는다. 항상 D로 달린다.",
    "- .claude/skills/equinox-auto-analyze/requirements.md에 사용자의 요구가 있다. 먼저 읽는다.",
    "- 커밋, 푸시, git pull, 콤마3 접속은 하지 않는다." + ("" if base else " CLAUDE.md의 세션 시작 절차도 따르지 않는다."),
    "- 근거가 부족하거나 고치면 다른 곳이 나빠지면 코드를 바꾸지 말고 이유를 적는다. 억지로 고치지 않는다.",
    "- 코드와 주석은 이 저장소의 방식대로 쓴다(들여쓰기 2칸, 영어 주석, 상수 옆에 근거가 된 주행과 시각).", "",
    "## 마지막 글", "한국어로 쉽고 짧게 쓴다. 제목 없이 다음 순서로: 원인, 바꾼 것, 확인한 결과(숫자), 확인하지 못한 것과 실제 주행에서 볼 점."]
  return "\n".join(lines)


# *** one job ***

class Job:
  def __init__(self, data):
    self.data = data
    self.process, self.stop_asked = None, False
    self.lock = threading.Lock()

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
    except FixError as e:
      self.save(step="stopped" if self.stop_asked else "failed", error=None if self.stop_asked else str(e))
    except Exception as e:
      self.save(step="stopped" if self.stop_asked else "failed", error=None if self.stop_asked else repr(e)[:400])
    finally:
      self.save(ended=time.time())
      if self.data["step"] != "ready":
        self.remove_tree()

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

  def tests(self):
    r = subprocess.run([sys.executable, os.path.join(HERE, "cartests.py"), self.tree, "--json"], capture_output=True, env=clean_env(), timeout=600,
                       check=False, creationflags=NO_WINDOW)
    try:
      out = json.loads(r.stdout.decode("utf8").strip().splitlines()[-1])
    except (ValueError, IndexError):
      raise FixError("차 코드의 시험을 돌리지 못했습니다: " + r.stderr.decode("utf8", "replace")[-300:]) from None
    return {"passed": sum(x["passed"] for x in out), "failed": [f"{x['name']}: {t}" for x in out for t in x["failed"]], "skipped": [x["name"] for x in out if x["skipped"]]}

  def judge(self):
    name, errors = judge.run_all(self.tree, progress=lambda i, n: self.save(progress=[i, n]))
    if errors:
      raise FixError(f"재생 비교를 하지 못한 주행이 {len(errors)}개 있습니다. 첫 번째: {errors[0]}")
    return name

  def before(self):
    self.step("base")
    self.save(tests_before=self.tests())
    self.judge()

  def ask_ai(self):
    self.step("ai")
    text = brief(self.data["moments"], self.data["note"])
    with open(os.path.join(self.dir, "brief.md"), "w", encoding="utf8") as f:
      f.write(text)
    path = claude()
    if path is None:
      raise FixError("Claude Code가 이 PC에 설치되어 있지 않습니다.")
    env = clean_env() | {"EQUINOX_FIX_TREE": self.tree, "EQUINOX_FIX_BASE": self.data["base"], "PYTHONDONTWRITEBYTECODE": "1",
                         "PATH": os.path.dirname(sys.executable) + os.pathsep + os.environ.get("PATH", "")}
    result, tail = None, ""
    with open(os.path.join(self.dir, "ai.jsonl"), "w", encoding="utf8") as log, open(os.path.join(self.dir, "ai.err"), "wb") as err:
      self.process = subprocess.Popen(arguments(path), cwd=self.tree, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, creationflags=NO_WINDOW)
      if self.stop_asked:
        self.kill()
      try:
        self.process.stdin.write(text.encode("utf8"))
        self.process.stdin.close()
      except OSError:
        pass                                     # it ended at once: the exit code and ai.err say why
      for raw in self.process.stdout:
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
          for t in told(m, self.tree):
            self.say(t)
      code = self.process.wait()
    self.process = None
    if self.stop_asked:
      raise FixError("멈춤")
    if result is None or result.get("is_error") or code != 0:
      why = (result or {}).get("result") or (result or {}).get("subtype")
      if not why:
        with open(os.path.join(self.dir, "ai.err"), encoding="utf8", errors="replace") as f:
          why = f.read()[-300:].strip() or tail[-300:]
      raise FixError(f"AI가 끝까지 일하지 못했습니다: {why}")
    self.save(answer=str(result.get("result") or "")[:8000])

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
    self.save(after=after, compare=result, targets=self.targets(after))
    self.step("ready")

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
    p = self.process
    if p is not None and p.poll() is None:
      subprocess.run(["taskkill", "/PID", str(p.pid), "/T", "/F"], capture_output=True, check=False, creationflags=NO_WINDOW) if os.name == "nt" else p.kill()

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

  def undo(self):
    if self.data["step"] != "applied":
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
    self.jobs, self.lock = {}, threading.Lock()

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
      if job.data["step"] in RUNNING:
        job.save(step="stopped", error="프로그램이 꺼져 중간에 멈췄습니다.")
        job.remove_tree()

  def running(self):
    return next((j for j in self.jobs.values() if j.data["step"] in RUNNING), None)

  def start(self, moments, note):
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
      job = Job({"id": name, "began": time.time(), "ended": None, "step": "copy", "progress": None, "error": None, "log": [], "moments": moments, "note": note})
      job.save()
      self.jobs[name] = job
    threading.Thread(target=job.run, daemon=True).start()
    return job

  def close(self):
    job = self.running()
    if job:
      job.stop()

  def list(self):
    return [{**{k: v for k, v in j.data.items() if k not in ("log", "diff")}, "steps": STEPS[j.data["step"]]} for j in sorted(self.jobs.values(), key=lambda j: j.id, reverse=True)][:20]
