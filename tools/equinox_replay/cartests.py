"""The car's own Equinox unit tests, run on this PC without pytest: the ones that need nothing built on the comma 3.

  python cartests.py [folder of the code] [part of a test file's name ...]      --json prints one line of JSON at the end
"""
import glob
import json
import math
import os
import sys
import tempfile
import types
from pathlib import Path

import carcode
from config import REPO

TESTS = "frogpilot/controls/tests/test_equinox_*.py"


class Approx:
  def __init__(self, value, rel=None, abs=None):
    self.value, self.rel, self.abs = value, rel, abs

  def close(self, x, y):
    rel = self.rel if self.rel is not None else (0. if self.abs is not None else 1e-6)
    return math.isclose(x, y, rel_tol=0., abs_tol=max(1e-12 if self.abs is None else self.abs, rel * abs(y)))

  def __eq__(self, other):
    if isinstance(self.value, (list, tuple)):
      return len(other) == len(self.value) and all(self.close(x, y) for x, y in zip(other, self.value, strict=True))
    return self.close(other, self.value)


class Raises:
  def __init__(self, kind):
    self.kind = kind

  def __enter__(self):
    return self

  def __exit__(self, kind, *_):
    if kind is None:
      raise AssertionError("nothing was raised")
    return issubclass(kind, self.kind)


class Mark:
  def __getattr__(self, name):
    def outer(*args, **_):
      def inner(f):
        if name == "parametrize":
          f.cases = getattr(f, "cases", []) + [args[:2]]
        return f
      return inner
    return outer


class MonkeyPatch:
  def __init__(self):
    self.old = []

  def setattr(self, thing, name, value):
    self.old.append((thing, name, getattr(thing, name)))
    setattr(thing, name, value)

  def undo(self):
    for thing, name, value in reversed(self.old):
      setattr(thing, name, value)


def pytest_stand_in():
  m = types.ModuleType("pytest")
  m.mark, m.approx, m.raises = Mark(), Approx, Raises
  return m


def cases(f):
  out = [{}]
  for names, values in getattr(f, "cases", []):
    names = [n.strip() for n in names.split(",")] if isinstance(names, str) else list(names)
    out = [{**c, **dict(zip(names, v if len(names) > 1 else (v,), strict=True))} for c in out for v in values]
  return out


def functions(space):
  for name, thing in list(space.items()):
    if name.startswith("test_") and callable(thing):
      yield name, thing
    elif name.startswith("Test") and isinstance(thing, type):
      for method in dir(thing):
        if method.startswith("test_"):
          yield f"{name}.{method}", getattr(thing(), method)


def run_file(path, rev):
  """{name, passed, failed: [text], skipped: why it cannot run on this PC}"""
  out = {"name": os.path.basename(path)[:-3], "passed": 0, "failed": [], "skipped": None}
  carcode.load(rev)                       # a fresh copy of the code for every file
  sys.modules["pytest"] = pytest_stand_in()
  space = {"__name__": out["name"], "__file__": path}
  try:
    with open(path, encoding="utf8") as f:
      exec(compile(f.read(), path, "exec"), space)
  except (ImportError, AttributeError, FileNotFoundError) as e:
    out["skipped"] = repr(e)[:200]
    return out
  except Exception as e:
    out["failed"].append(f"cannot be read: {e!r}"[:300])
    return out
  for name, f in functions(space):
    code = f.__code__
    wants = code.co_varnames[:code.co_argcount]
    for case in cases(f):
      patch = MonkeyPatch()
      try:
        with tempfile.TemporaryDirectory() as folder:
          given = {"monkeypatch": patch, "tmp_path": Path(folder)}
          f(**case, **{k: v for k, v in given.items() if k in wants})
        out["passed"] += 1
      except Exception as e:
        out["failed"].append(f"{name}{case or ''}: {e!r}"[:300])
      finally:
        patch.undo()
  return out


def main():
  args = [a for a in sys.argv[1:] if a != "--json"]
  root = args.pop(0) if args and os.path.isdir(args[0]) else REPO
  root = os.path.abspath(root)
  out = []
  for path in sorted(glob.glob(os.path.join(root, TESTS))):
    if args and not any(a in os.path.basename(path) for a in args):
      continue
    r = run_file(path, root)
    out.append(r)
    if "--json" not in sys.argv:
      print(f"{r['name']:32} " + (f"cannot run on this PC: {r['skipped']}" if r["skipped"] else f"passed {r['passed']}, failed {len(r['failed'])}"))
      for line in r["failed"][:10]:
        print("    " + line)
  if "--json" in sys.argv:
    print(json.dumps(out, ensure_ascii=False))
  return 1 if any(r["failed"] for r in out) else 0


if __name__ == "__main__":
  sys.exit(main())
