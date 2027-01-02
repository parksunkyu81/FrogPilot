"""Equinox custom: the few things of pytest that equinox-custom's tests use, on unittest, which openpilot 1.0 runs its tests with.

  from openpilot.frogpilot.common.tests import equinox_cases as pytest
  ...
  TestPedal = pytest.collect(globals())      # the last line: every test_ function of the file, a case each
"""
import inspect
import math
import tempfile
import unittest

from contextlib import ExitStack
from pathlib import Path
from unittest import mock


class approx:
  def __init__(self, value, rel=None, abs=None):
    self.value, self.rel, self.abs = value, rel, abs

  def close(self, x, y):
    rel = self.rel if self.rel is not None else (0. if self.abs is not None else 1e-6)
    return math.isclose(x, y, rel_tol=0., abs_tol=max(1e-12 if self.abs is None else self.abs, rel * abs(y)))

  def __eq__(self, other):
    if isinstance(self.value, (list, tuple)):
      return len(other) == len(self.value) and all(self.close(x, y) for x, y in zip(other, self.value, strict=True))
    return self.close(other, self.value)

  def __repr__(self):
    return f"about {self.value}"


class mark:
  @staticmethod
  def parametrize(names, values):
    def add(f):
      f.equinox_cases = [*getattr(f, "equinox_cases", []), ([name.strip() for name in names.split(",")], list(values))]
      return f
    return add


def cases(f):
  out = [{}]
  for names, values in getattr(f, "equinox_cases", []):
    out = [{**case, **dict(zip(names, value if len(names) > 1 else (value,), strict=True))} for case in out for value in values]
  return out


class MonkeyPatch:
  def __init__(self, stack):
    self.stack = stack

  def setattr(self, target, name, value):
    self.stack.enter_context(mock.patch.object(target, name, value))


def run(f, case):
  wants = inspect.signature(f).parameters
  with ExitStack() as stack:
    if "tmp_path" in wants:
      case = {**case, "tmp_path": Path(stack.enter_context(tempfile.TemporaryDirectory(ignore_cleanup_errors=True)))}
    if "monkeypatch" in wants:
      case = {**case, "monkeypatch": MonkeyPatch(stack)}
    f(**case)


def collect(space):
  def method(f, case):
    return lambda self: run(f, case)

  tests = {}
  for name, f in space.items():
    if name.startswith("test_") and callable(f):
      for i, case in enumerate(cases(f)):
        tests[f"{name}_{i}" if case else name] = method(f, case)
  return type("EquinoxCases", (unittest.TestCase,), {**tests, "__module__": space["__name__"]})
