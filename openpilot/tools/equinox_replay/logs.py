"""Reads a log of openpilot 1.0 or of the branch before it (equinox-custom, openpilot 0.10), and gives both the same way: the names of 1.0.

openpilot's own messages are the same bytes in both versions, only some names changed: they are all read with the schema of 1.0. The places for a
fork's own messages hold something else in the old branch. Those are read with the old schema and handed on under the names of 1.0 (OWN).
"""
import functools
import io
import json
import os
import shutil
import subprocess
import tarfile
from types import SimpleNamespace

from config import CACHE, REPO

OLD_REV = "99f0a0bd"           # equinox-custom: a commit with the old messages. Its schema also reads the drives before it, fields were only added
OLD_VERSION = "0."             # initData.version of the old branch starts like this

ALL = {"traversal_limit_in_words": 2**63 - 1}

_new = _old = None


def _load(folder):
  """Every schema with a parser of its own: both versions use the same numbers for different messages."""
  import capnp
  capnp.remove_import_hook()
  parser = capnp.SchemaParser()
  return {name: parser.load(os.path.join(folder, name + ".capnp"), imports=[folder]) for name in ("log", "car", "custom")}


def _put_together(name, files):
  """files: {name in the folder: bytes}. The schema files refer to each other in ways that only work on the comma 3 (a link, a path of the build)."""
  out = os.path.join(CACHE, "schema", f"{name}-{os.getpid()}")
  try:
    for path, data in files.items():
      os.makedirs(os.path.dirname(os.path.join(out, path)), exist_ok=True)
      with open(os.path.join(out, path), "wb") as f:
        f.write(data)
    return _load(out)
  finally:
    shutil.rmtree(out, ignore_errors=True)


def schemas():
  """{log, car, custom} of openpilot 1.0, from the working folder."""
  global _new
  if _new is None:
    files = {}
    for path, source in {**{n: "openpilot/cereal/" + n for n in ("log.capnp", "custom.capnp", "deprecated.capnp")},
                         "car.capnp": "opendbc_repo/opendbc/car/car.capnp", "include/c++.capnp": "opendbc_repo/opendbc/car/include/c++.capnp"}.items():
      with open(os.path.join(REPO, source), "rb") as f:
        files[path] = f.read()
    _new = _put_together("new", files)
  return _new


def old_schemas():
  """{log, car, custom} of equinox-custom, from git."""
  global _old
  if _old is None:
    names = {"cereal/log.capnp": "log.capnp", "cereal/custom.capnp": "custom.capnp", "cereal/legacy.capnp": "legacy.capnp", "cereal/include/c++.capnp": "include/c++.capnp",
             "opendbc_repo/opendbc/car/car.capnp": "car.capnp"}
    r = subprocess.run(["git", "-C", REPO, "archive", OLD_REV, *names], capture_output=True, check=False, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if r.returncode:
      raise RuntimeError(f"옛 기록을 읽으려면 equinox-custom 브랜치가 git에 있어야 합니다 ({OLD_REV})")
    with tarfile.open(fileobj=io.BytesIO(r.stdout)) as t:
      _old = _put_together("old", {names[m.name]: t.extractfile(m).read() for m in t if m.isfile()})
  return _old


def unpack(path):
  import zstandard
  with open(path, "rb") as f:
    return zstandard.ZstdDecompressor().stream_reader(f).read()


def is_old(raw):
  """The first message of every segment is initData."""
  for i, e in enumerate(schemas()["log"].Event.read_multiple_bytes(raw, **ALL)):
    if e.which() == "initData":
      return str(e.initData.version).startswith(OLD_VERSION)
    if i > 50:
      break
  return False


# *** the old branch's messages, seen as those of 1.0 ***

class Renamed:
  """A message with some of its fields under another name."""
  __slots__ = ("_base", "_names")

  def __init__(self, base, names):
    self._base, self._names = base, names

  def __getattr__(self, name):
    return getattr(self._base, self._names.get(name, name))


PLAN = {"equinoxRedLight": "redLight", "equinoxDesiredGap": "desiredFollowDistance"}
CAR = {"equinoxMainPaused": "pauseLongitudinal", "equinoxLateralAllowed": "alwaysOnLateralAllowed", "equinoxLateralActive": "alwaysOnLateralEnabled",
       "equinoxLateralWaiting": "alwaysOnLateralWaiting"}


@functools.lru_cache(8)
def _settings(text):
  """The settings as 1.0 has them: the names of the Equinox are the same, but the lens offset is in cm there."""
  toggles = json.loads(text)
  if "equinox_lens_offset" in toggles:
    toggles["equinox_lens_offset"] *= 100.
  return json.dumps(toggles)


OWN = {
  "frogpilotPlan": (("equinoxPlan", lambda m: Renamed(m, PLAN)), ("frogpilotLongitudinalPlan", lambda m: m)),
  "frogpilotModelV2": (("equinoxModel", lambda m: m),),
  "frogpilotCarState": (("equinoxCarState", lambda m: Renamed(m, CAR)),),
  "frogpilotProcessState": (("frogpilotToggles", lambda m: SimpleNamespace(toggles=_settings(str(m.frogpilotToggles)) if m.frogpilotToggles else "")),),
  "frogpilotSelfdriveState": (("oldAlerts", lambda m: m),),         # 1.0 has them in selfdriveState
  "equinoxNavi": (("equinoxNavi", lambda m: m),),
  "equinoxLaneCentre": (("equinoxLaneCentre", lambda m: m),),
}


class Event:
  """An event of the old branch's own, looking like one of 1.0."""
  def __init__(self, event, name, message):
    self.logMonoTime, self.valid, self.name = event.logMonoTime, event.valid, name
    setattr(self, name, message)

  def which(self):
    return self.name


def _own_places():
  """The names 1.0 has for the places of a fork's own messages."""
  fields = schemas()["log"].Event.schema.node.struct.fields
  own = range(107, 117), range(136, 146)
  return {f.name for f in fields if f.ordinal.which() == "explicit" and any(f.ordinal.explicit in r for r in own)}


def read(raw):
  """Every event of a log that was unpacked, in its order. Events this schema does not know are left out. Raises where the log is cut off."""
  new = schemas()["log"].Event.read_multiple_bytes(raw, **ALL)
  old = old_schemas()["log"].Event.read_multiple_bytes(raw, **ALL) if is_old(raw) else None
  places = _own_places()
  for e in new:
    o = next(old) if old else None
    try:
      w = e.which()
    except Exception:          # a message this schema does not know
      continue
    if not old or w not in places:
      yield w, e
      continue
    w = o.which()
    for name, see in OWN.get(w, ()):
      yield name, Event(o, name, see(getattr(o, w)))
