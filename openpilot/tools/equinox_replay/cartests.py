"""The car's own Equinox unit tests, run on this PC: what is compiled on the comma 3 is replaced with stand-ins.

  python cartests.py [folder of the code] [part of a test file's name ...]      --json prints one line of JSON at the end
"""
import glob
import importlib.util
import json
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

from config import REPO

TESTS = "openpilot/frogpilot/**/tests/test_equinox_*.py"
AT_ONCE = 6
LIMIT_S = 120


# *** in a process of its own for every file ***

def stand_ins(root):
  """Lets the code of the folder be loaded on Windows, without its compiled parts."""
  import asyncio  # noqa: F401  these look for modules of Linux, so they come before the stand-ins
  import concurrent.futures  # noqa: F401
  import importlib.abc
  import importlib.machinery
  import logging
  import multiprocessing  # noqa: F401
  import types
  import unittest.mock
  from contextlib import AbstractContextManager

  import capnp  # noqa: F401
  import numpy  # noqa: F401
  import requests  # noqa: F401
  MagicMock = unittest.mock.MagicMock

  sys.path[:0] = [root, os.path.join(root, "opendbc_repo"), os.path.join(root, "msgq_repo")]
  walk = os.walk

  def walk_with_slashes(top, *args, **kwargs):       # openpilot splits paths at /
    for folder, folders, files in walk(top, *args, **kwargs):
      yield folder.replace("\\", "/"), folders, files
  os.walk = walk_with_slashes

  class Finder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name, path, target=None):
      if name == "_overlapped" or name.split(".")[0] in ("openpilot", "opendbc") and not name.endswith(("_pyx", "_py")):
        return None
      return importlib.machinery.ModuleSpec(name, self, is_package=True)

    def create_module(self, spec):
      m = MagicMock(name=spec.name)
      m.__path__, m.__spec__, m.__name__, m.__file__ = [], spec, spec.name, "stand-in"
      return m

    def exec_module(self, m):
      pass

  class Params:
    store = {}

    def __init__(self, *args, **kwargs):
      pass

    def get(self, key, *args, **kwargs):
      return self.store.get(key)

    def get_bool(self, key, *args, **kwargs):
      return bool(self.store.get(key))

    def put(self, key, value, *args, **kwargs):
      self.store[key] = value
    put_bool = put_nonblocking = put_bool_nonblocking = put

    def remove(self, key):
      self.store.pop(key, None)

    def check_key(self, key):
      return True

    def all_keys(self):
      return []

    def get_param_path(self, *args):
      return ""

  class OpenpilotPrefix(AbstractContextManager):
    def __init__(self, *args, **kwargs):
      pass

    def __exit__(self, *args):
      return False

  def module(name, **values):
    m = sys.modules[name] = types.ModuleType(name)
    m.__dict__.update(values)

  nothing = lambda *args, **kwargs: None
  cloudlog = logging.getLogger("cloudlog")
  cloudlog.event = cloudlog.timestamp = nothing
  module("openpilot.common.params", Params=Params, UnknownKeyName=KeyError, ParamKeyType=MagicMock(), ParamKeyFlag=MagicMock())
  module("openpilot.common.swaglog", cloudlog=cloudlog, ForwardingHandler=lambda *a, **k: logging.NullHandler(), add_file_handler=nothing, ipchandler=logging.NullHandler())
  module("openpilot.common.prefix", OpenpilotPrefix=OpenpilotPrefix)
  module("openpilot.system.manager.manager", manager_init=nothing, manager_cleanup=nothing)
  for name in ("opendbc.safety.tests.libsafety", "opendbc.safety.tests.libsafety.libsafety_py"):
    sys.modules[name] = MagicMock()
  sys.meta_path.append(Finder())


def one(root, name):
  import unittest
  stand_ins(root)
  unittest.main(module=None, argv=["cartests", name])


# *** all of them ***

def run_file(path, root):
  """{name, passed, failed: [text], skipped: why it cannot run on this PC}"""
  out = {"name": os.path.basename(path)[:-3], "passed": 0, "failed": [], "skipped": None}
  module = os.path.relpath(path, root).replace("\\", "/")[:-3].replace("/", ".")
  with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:          # some of them write files where they are
    try:
      r = subprocess.run([sys.executable, "-X", "utf8", "-W", "ignore", os.path.abspath(__file__), "--one", root, module], cwd=folder, capture_output=True, text=True,
                         encoding="utf8", errors="replace", timeout=LIMIT_S, check=False, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except subprocess.TimeoutExpired:
      out["failed"].append(f"not done after {LIMIT_S} s")
      return out
  parts = re.split(r"^={70}\n(?=ERROR|FAIL)", r.stderr, flags=re.M)
  for part in parts[1:]:
    head, *rest = part.split("\n" + "-" * 70 + "\n", 2)
    text = (rest[0] if rest else "").strip().splitlines()
    out["failed"].append(f"{head.split(' (')[0].split(': ', 1)[-1]}: {text[-1] if text else ''}"[:300])
  if out["failed"] == [] and "MagicMock" in r.stderr and importlib.util.find_spec("raylib") is None:
    out["skipped"] = "it draws, and this PC has no raylib"
    return out
  ran = re.search(r"^Ran (\d+) test", r.stderr, re.M)
  if ran is None:
    out["failed"] = ["cannot be run: " + r.stderr.strip()[-250:]]
  elif "unittest.loader._FailedTest" in r.stderr:
    error = re.findall(r"^(\w*(?:Error|Exception)\b.*)$", r.stderr, re.M)
    kind = error[-1] if error else ""
    if kind.startswith(("ImportError", "ModuleNotFoundError")):
      out["skipped"], out["failed"] = kind[:200], []
    else:
      out["failed"] = [f"cannot be read: {kind}"[:300]]
  else:
    out["passed"] = int(ran[1]) - len(out["failed"])
  return out


def main():
  if sys.argv[1:2] == ["--one"]:
    return one(*sys.argv[2:4])
  args = [a for a in sys.argv[1:] if a != "--json"]
  root = os.path.abspath(args.pop(0) if args and os.path.isdir(args[0]) else REPO)
  files = [p for p in sorted(glob.glob(os.path.join(root, TESTS), recursive=True)) if not args or any(a in os.path.basename(p) for a in args)]
  out = []
  with ThreadPoolExecutor(AT_ONCE) as pool:
    for r in pool.map(lambda p: run_file(p, root), files):
      out.append(r)
      if "--json" not in sys.argv:
        print(f"{r['name']:36} " + (f"cannot run on this PC: {r['skipped']}" if r["skipped"] else f"passed {r['passed']}, failed {len(r['failed'])}"), flush=True)
        for line in r["failed"][:10]:
          print("    " + line)
  if "--json" in sys.argv:
    print(json.dumps(out, ensure_ascii=False))
  return 1 if any(r["failed"] for r in out) else 0


if __name__ == "__main__":
  sys.exit(main())
