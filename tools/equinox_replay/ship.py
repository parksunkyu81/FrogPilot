"""The way of an AI fix into the car: commit and push to equinox-custom, then git pull and a restart on the comma 3.

The comma 3 is only touched while it says the car is off (IsOnroad 0 and IsOffroad 1), right before every change. It is never forced: a
comma 3 with files of its own, another branch, or an update that has to be compiled is left as it is, and the owner is told.
"""
import os
import subprocess
import tempfile
import time

import device
from config import REPO

BRANCH = "equinox-custom"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
SEARCH = 180.       # [s] between two searches of the whole network: a fix that waits for the comma 3 asks every 45 s

# $1 the commit the car must have, $2 1 when it may be restarted, or "look": change nothing, only see whether it runs that commit. One word on the last line says how it ended. New code only runs after a restart: the restart is
# skipped when the comma 3 was already started with it.
PULL = r"""
DIR=${EQ_DIR:-/data/openpilot}; PARAMS=${EQ_PARAMS:-/data/params/d}; REBOOT=${EQ_REBOOT:-sudo reboot}; BRANCH=equinox-custom
off() { [ "$(cat $PARAMS/IsOnroad 2>/dev/null)" = 0 ] && [ "$(cat $PARAMS/IsOffroad 2>/dev/null)" = 1 ]; }
cd "$DIR" || { echo missing; exit; }
off || { echo driving; exit; }
[ "$(git rev-parse --abbrev-ref HEAD)" = $BRANCH ] || { echo branch; exit; }
if ! git merge-base --is-ancestor $1 HEAD 2>/dev/null; then
  [ "$2" = look ] && { echo behind; exit; }
  [ -z "$(git status --porcelain --untracked-files=no)" ] || { git status --porcelain --untracked-files=no | head -5; echo dirty; exit; }
  git fetch -q origin $BRANCH || { echo network; exit; }
  git merge-base --is-ancestor $1 FETCH_HEAD 2>/dev/null || { echo behind; exit; }
  git merge-base --is-ancestor HEAD FETCH_HEAD || { echo diverged; exit; }
  git diff --name-only HEAD FETCH_HEAD | grep -Eq '\.(cc|cpp|c|h|hpp|pyx|pxd|capnp)$|SCons' && { echo compile; exit; }
  git diff --raw HEAD FETCH_HEAD | grep -Eq '^:[0-9]+ 160000 |^:160000 ' && { echo compile; exit; }
  off || { echo driving; exit; }
  git merge -q --ff-only FETCH_HEAD || { echo failed; exit; }
  sync
fi
moved=$(stat -c %Y .git/logs/HEAD)
[ "$(date +%s)" -lt "$moved" ] && { echo network; exit; }       # started a moment ago: the clock is not set yet
boot=${EQ_BOOT:-$(awk '/btime/{print $2}' /proc/stat)}
[ "$moved" -lt "$boot" ] && { echo running; exit; }
off || { echo pulled; exit; }
[ "$2" = 1 ] || { echo stuck; exit; }
echo restart; sync; $REBOOT
"""
# word: (done, may it get better by waiting, what the window says)
ENDS = {
  "running": (True, False, "콤마3가 새 코드로 켜져 있습니다."),
  "restart": (False, True, "콤마3가 새 코드를 받고 다시 켜지는 중입니다."),
  "pulled": (False, True, "콤마3가 새 코드를 받았습니다. 주행이 끝나면 다시 켭니다."),
  "driving": (False, True, "주행 중입니다. 시동을 끄면 넣습니다."),
  "network": (False, True, "콤마3가 인터넷에 연결되면 넣습니다."),
  "behind": (False, True, "GitHub에 올라간 것이 콤마3에 보이기를 기다립니다."),
  "offline": (False, True, "콤마3에 연결되면 넣습니다. 콤마3가 꺼져 있거나 다른 네트워크에 있습니다."),
  "dirty": (False, False, "콤마3에 직접 고친 파일이 있어 넣지 않았습니다."),
  "branch": (False, False, "콤마3가 equinox-custom이 아닌 브랜치를 쓰고 있어 넣지 않았습니다."),
  "diverged": (False, False, "콤마3에 GitHub에 없는 커밋이 있어 넣지 않았습니다."),
  "compile": (False, False, "콤마3에서 새로 빌드해야 하는 변경이 섞여 있어 자동으로 넣지 않았습니다."),
  "missing": (False, False, "콤마3에서 /data/openpilot을 찾지 못했습니다."),
  "stuck": (False, False, "콤마3를 두 번 다시 켰는데도 새 코드로 켜진 것이 확인되지 않습니다."),
  "failed": (False, False, "콤마3에서 git pull이 실패했습니다."),
}


class ShipError(Exception):
  """Shown to the owner as it is."""


_searched, _problem = float("-inf"), None


def comma3():
  """The ssh command to the comma 3, at whatever address it has now, or None."""
  global _searched, _problem
  found = device.find(search=False)
  if not found and time.monotonic() - _searched > SEARCH:
    try:
      found, _problem = device.find(), None
    except device.DeviceError as e:
      _problem = e
    _searched = time.monotonic()
  if not found and _problem:
    raise _problem                  # still the reason until the next search
  return found and device.ssh(found["host"])


def pull(commit, restart="1"):
  """Brings the comma 3 to a version that has the commit: (word of ENDS, detail)."""
  try:
    ssh = comma3()
    if not ssh:
      return "offline", ""
    r = subprocess.run([*ssh, f"bash -s -- {commit} {restart}"], input=PULL.encode(), capture_output=True, timeout=240, check=False, creationflags=NO_WINDOW)
  except device.DeviceError as e:
    return "offline", str(e)
  except (OSError, subprocess.TimeoutExpired):
    return "offline", ""
  lines = r.stdout.decode("utf8", "replace").split("\n")
  words = [x.strip() for x in lines if x.strip()]
  if words and words[-1] in ENDS:
    return words[-1], " / ".join(words[:-1])[:300]
  return "offline", ""


# *** git on this PC ***

def git(*args, repo=REPO, data=None, check=True):
  env = os.environ | {"GIT_TERMINAL_PROMPT": "0", "GCM_INTERACTIVE": "never"}
  r = subprocess.run(["git", "-C", repo, *args], input=data, capture_output=True, check=False, creationflags=NO_WINDOW, env=env, timeout=300)
  if check and r.returncode != 0:
    raise ShipError(f"git {args[0]} 실패: " + (r.stderr or r.stdout).decode("utf8", "replace").strip()[-300:])
  return r.stdout.decode("utf8", "replace").strip()


def head():
  return git("rev-parse", "HEAD")


def on_github():
  return (git("ls-remote", "origin", "refs/heads/" + BRANCH).split() or [""])[0]


def in_step():
  """The working folder must be exactly what is on GitHub: a push must take nothing along but the fix."""
  if git("rev-parse", "--abbrev-ref", "HEAD") != BRANCH:
    raise ShipError(f"작업 폴더가 {BRANCH} 브랜치가 아니라서 푸시하지 않았습니다.")
  if head() != on_github():
    raise ShipError("작업 폴더와 GitHub의 커밋이 달라 푸시하지 않았습니다. 먼저 git pull이나 푸시로 맞춰 주세요.")


def commit(files, message):
  """Commits these files and nothing else: other uncommitted or staged work stays as it is."""
  git("add", "--", *files)
  with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False, encoding="utf8", newline="\n") as f:
    f.write(message)
  try:
    git("commit", "--only", "-F", f.name, "--", *files)
  finally:
    os.remove(f.name)
  return head()


def push(done):
  git("push", "origin", f"{done}:refs/heads/{BRANCH}")
  if on_github() != done:
    raise ShipError("푸시했지만 GitHub에서 확인되지 않습니다.")


def revert(done):
  """A new commit that takes the fix out again."""
  in_step()
  names = git("show", "--name-only", "--format=", done).splitlines()
  if git("status", "--porcelain", "--", *names):
    raise ShipError("그 뒤에 같은 파일을 고친 것이 있어 자동으로 뺄 수 없습니다: " + ", ".join(names))
  if git("diff", "--cached", "--name-only"):
    raise ShipError("커밋하려고 올려 둔(staged) 파일이 있어 자동으로 뺄 수 없습니다.")
  try:
    git("revert", "--no-edit", done)
  except ShipError:
    git("revert", "--abort", check=False)
    raise ShipError("그 뒤에 같은 곳을 고친 커밋이 있어 자동으로 뺄 수 없습니다.") from None
  new = head()
  push(new)
  return new
