"""The car's own ATC code, loaded on this PC: the version a drive ran (from git), the working folder, or another folder with the
same files in it (the copy an AI fix is made in, see fix.py).

Nothing is copied: the files of the repository are run as they are. Only what needs the comma 3 is replaced
(params, the real-time loop). One process holds one version at a time.
"""
import hashlib
import importlib
import importlib.abc
import importlib.machinery
import os
import subprocess
import sys
import types
from unittest.mock import MagicMock

import ingest
from config import REPO

NOW = "now"          # the working folder
LIB = "frogpilot/controls/lib/"
MODULES = {"turn": "equinox_auto_turn_control", "desire": "equinox_desire", "atc": "equinox_atc", "speed": "equinox_speed_limiter"}
FILES = [LIB + f + ".py" for f in (*MODULES.values(), "equinox_coast_learner", "equinox_speed_bump")]


class CodeMissing(Exception):
  """This PC's git does not have the commit the car ran."""


def git(*args, repo=REPO):
  return subprocess.run(["git", "-C", repo, *args], capture_output=True, check=True).stdout


def folder(rev):
  """Where the files of this version are, or None for a commit."""
  return REPO if rev == NOW else rev if os.path.isabs(rev) else None


def has_commit(rev):
  return subprocess.run(["git", "-C", REPO, "cat-file", "-e", rev + "^{commit}"], capture_output=True, check=False).returncode == 0


def code_id(rev):
  """What the results are filed under: the commit, or for a folder a hash of its ATC files."""
  root = folder(rev)
  if root is None:
    return rev[:12]
  h = hashlib.sha1()
  for name in FILES:
    path = os.path.join(root, name)
    if os.path.exists(path):
      with open(path, "rb") as f:
        h.update(f.read().replace(b"\r\n", b"\n"))
  return "now-" + h.hexdigest()[:12]


class _Finder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
  """openpilot.x.y -> x/y.py of one version of the repository."""
  def __init__(self, rev):
    self.rev, self.root = rev, folder(rev)
    self.files = None if self.root else set(git("ls-tree", "-r", "--name-only", rev, "frogpilot", "selfdrive", "common").decode().splitlines())

  def source(self, path):
    if self.root:
      with open(os.path.join(self.root, path), encoding="utf8") as f:
        return f.read()
    return git("show", f"{self.rev}:{path}").decode("utf8")

  def exists(self, path):
    return os.path.isfile(os.path.join(self.root, path)) if self.root else path in self.files

  def find_spec(self, name, path, target=None):
    if not name.startswith("openpilot."):
      return None
    file = name[len("openpilot."):].replace(".", "/") + ".py"
    is_file = self.exists(file)
    return importlib.machinery.ModuleSpec(name, self, origin=file if is_file else None, is_package=not is_file)

  def create_module(self, spec):
    return None

  def exec_module(self, module):
    origin = module.__spec__.origin
    if origin is not None:
      module.__file__ = os.path.join(self.root or REPO, origin)
      exec(compile(self.source(origin), module.__file__ if self.root else f"{self.rev[:9]}:{origin}", "exec"), module.__dict__)


def _package(name, path):
  m = types.ModuleType(name)
  m.__path__ = path
  return m


def load(rev):
  """{turn, desire, atc, speed}: the modules of that version."""
  root = folder(rev)
  if root is None and not has_commit(rev):
    raise CodeMissing(rev)
  for name in [n for n in sys.modules if n == "openpilot" or n.startswith("openpilot.")]:
    del sys.modules[name]
  sys.meta_path[:] = [f for f in sys.meta_path if not isinstance(f, _Finder)]
  sys.meta_path.insert(0, _Finder(rev))

  cereal = types.ModuleType("cereal")
  cereal.__dict__.update(ingest.schemas())
  sys.modules["cereal"] = cereal
  sys.modules["openpilot"] = _package("openpilot", [])
  sys.modules["opendbc"] = _package("opendbc", [os.path.join(root or REPO, "opendbc_repo", "opendbc")])
  realtime = types.ModuleType("openpilot.common.realtime")
  realtime.DT_CTRL, realtime.DT_MDL = 0.01, 0.05
  sys.modules["openpilot.common.realtime"] = realtime
  for name in ("openpilot.common.params", "openpilot.common.params_pyx", "openpilot.common.swaglog"):
    sys.modules[name] = MagicMock()

  out = {}
  for key, name in MODULES.items():
    out[key] = importlib.import_module("openpilot.frogpilot.controls.lib." + name)
  return types.SimpleNamespace(rev=rev, **out)
