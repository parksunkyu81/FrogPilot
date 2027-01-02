"""The car's own steering and pedal code, loaded on this PC: controlsd.Controls and the GM CarController of one folder.

Nothing is copied: the files of the folder run as they are. Replaced is only what needs the comma 3: messages (the log gives them), params, the
hardware, the CAN packing, and modeld, which is only read for one number. One process holds one version at a time (carcode.py).

Only openpilot 1.0: the code of the drives before it (equinox-custom) has another controlsd. Such a drive is compared with what it recorded.
"""
import io
import importlib
import json
import os
import re
import shutil
import sys
import tarfile
import types
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np

import carcode
import logs
from config import CACHE

# what the replay really runs: an AI fix that changes another file cannot be confirmed by it (fix.py)
LIB = carcode.LIB
CONTROLS = "openpilot/selfdrive/controls/"
FILES = [CONTROLS + "controlsd.py", CONTROLS + "lib/latcontrol.py", CONTROLS + "lib/latcontrol_torque.py", CONTROLS + "lib/longcontrol.py", CONTROLS + "lib/drive_helpers.py",
         "openpilot/common/pid.py", LIB + "equinox_lateral.py", LIB + "equinox_turn_help.py", LIB + "equinox_lane_centre.py", LIB + "equinox_steer_cutoff.py",
         LIB + "equinox_catch_up.py", LIB + "equinox_pedal_resume.py", "openpilot/frogpilot/car/tunes/equinox_gm_tune.py", LIB + "equinox_atc.py", LIB + "equinox_desire.py",
         "openpilot/frogpilot/selfdrive/car/equinox_always_on_lateral.py", "opendbc_repo/opendbc/car/gm/carcontroller.py", "opendbc_repo/opendbc/car/gm/values.py",
         "opendbc_repo/opendbc/car/gm/interface.py", "opendbc_repo/opendbc/car/lateral.py"]
MODELD = "openpilot/selfdrive/modeld/modeld.py"
SETTINGS = "openpilot/frogpilot/common/frogpilot_variables.py"
NEEDED = ("openpilot/selfdrive/controls", "openpilot/selfdrive/locationd", "openpilot/selfdrive/modeld/constants.py", MODELD, "openpilot/common", "openpilot/frogpilot",
          "opendbc_repo/opendbc/__init__.py", "opendbc_repo/opendbc/car", "opendbc_repo/opendbc/safety/__init__.py")
OLD = os.path.join(CACHE, "code")
CAR = "CHEVROLET_EQUINOX_CC"
ALWAYS_ON_LATERAL, BRAKE_PAUSES_LONG = 32, 128          # opendbc/safety/__init__.py, the same in both branches


def code_id(root):
  """What a result is filed under: a hash of the files the replay runs."""
  import hashlib
  h = hashlib.sha1()
  for name in FILES:
    path = os.path.join(root, name)
    if os.path.exists(path):
      with open(path, "rb") as f:
        h.update(name.encode() + f.read().replace(b"\r\n", b"\n"))
  return h.hexdigest()[:12]


def folder(rev):
  """The folder of a version. A commit's files are taken out of git once and kept in the cache."""
  if carcode.folder(rev):
    return carcode.folder(rev)
  if not carcode.has_commit(rev) or carcode.is_old(rev):
    raise carcode.CodeMissing(rev)
  rev = carcode.git("rev-parse", rev + "^{commit}").decode().strip()        # a branch or HEAD~1 is another commit tomorrow
  out = os.path.join(OLD, rev[:12])
  if not os.path.isdir(out):
    tmp = f"{out}.{os.getpid()}"
    os.makedirs(tmp, exist_ok=True)
    have = set(carcode.git("ls-tree", "-r", "--name-only", rev).decode("utf8").splitlines())
    names = [n for n in NEEDED if any(x == n or x.startswith(n + "/") for x in have)]
    with tarfile.open(fileobj=io.BytesIO(carcode.git("archive", rev, *names))) as t:
      for m in t:
        if m.isfile() and m.name.endswith((".py", ".json", ".toml")):
          t.extract(m, tmp, filter="data")
    try:
      os.replace(tmp, out)
    except OSError:                    # another process was faster
      if not os.path.isdir(out):
        raise
      shutil.rmtree(tmp, ignore_errors=True)
  return out


def _rot_from_euler(e):
  r, p, y = (float(x) for x in e)
  cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
  return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def _euler_from_rot(m):
  m = np.asarray(m)
  return np.array([np.arctan2(m[2, 1], m[2, 2]), np.arcsin(np.clip(-m[2, 0], -1., 1.)), np.arctan2(m[1, 0], m[0, 0])])


def _mock(*_, **__):
  return MagicMock()


def _module(name, **values):
  m = types.ModuleType(name)
  m.__dict__.update(values)
  sys.modules[name] = m
  return m


def load(root):
  """{controlsd, interface}: the modules of the code in the folder root."""
  for name in [n for n in sys.modules if n.split(".")[0] in ("openpilot", "opendbc", "cereal")]:
    del sys.modules[name]
  sys.meta_path[:] = [f for f in sys.meta_path if not isinstance(f, carcode._Finder)]
  sys.meta_path.insert(0, carcode._Finder(root))

  schemas = logs.schemas()
  car = schemas["car"]
  sys.modules["openpilot"] = carcode._package("openpilot", [])
  sys.modules["opendbc"] = carcode._package("opendbc", [os.path.join(root, "opendbc_repo", "opendbc")])
  messaging = _module("openpilot.cereal.messaging", SubMaster=_mock, PubMaster=_mock, new_message=_mock, log_from_bytes=lambda data, _: data)
  _module("openpilot.cereal", log=schemas["log"], custom=schemas["custom"], messaging=messaging).__path__ = []
  sys.modules["openpilot"].cereal = sys.modules["openpilot.cereal"]
  kinds = ("CarState", "RadarData", "CarControl", "CarParams")          # one definition for the log and the car's code
  _module("opendbc.car.structs", car=car, **{k: getattr(car, k) for k in kinds}, **{k + "T": object for k in kinds})
  _module("opendbc.can", CANPacker=_mock, CANParser=_mock, CANDefine=_mock).__path__ = []
  _module("opendbc.can.parser", MAX_BAD_COUNTER=5)

  dt = {"DT_CTRL": .01, "DT_MDL": .05, "DT_HW": .5, "DT_DMON": .05}
  _module("openpilot.common.realtime", **dt, Priority=MagicMock(), Ratekeeper=_mock, config_realtime_process=lambda *a, **k: None, set_core_affinity=lambda *a, **k: None)
  for name in ("openpilot.common.params", "openpilot.common.swaglog", "openpilot.common.hardware"):
    sys.modules[name] = MagicMock()
  _module("openpilot.common.transformations.orientation", rot_from_euler=_rot_from_euler, euler_from_rot=_euler_from_rot)
  with open(os.path.join(root, MODELD), encoding="utf8") as f:
    smooth = re.search(r"^LAT_SMOOTH_SECONDS\s*=\s*([\d.]+)", f.read(), re.M)
  _module("openpilot.selfdrive.modeld.modeld", LAT_SMOOTH_SECONDS=float(smooth[1]))

  # only the GM interface: the others are not needed and take a second to read
  interface = importlib.import_module("opendbc.car.gm.interface").CarInterface
  _module("opendbc.car.car_helpers", interfaces={CAR: interface})
  controlsd = importlib.import_module("openpilot.selfdrive.controls.controlsd")
  return SimpleNamespace(root=root, controlsd=controlsd, interface=interface)


def car_params(code, old):
  """What 1.0 takes this car for, for a drive that was made with equinox-custom. old: what that had."""
  pedal = 0x201                          # the comma pedal's sensor: with it openpilot drives the gas
  CP = code.interface.get_params(CAR, {0: {pedal: 6}, 1: {}, 2: {}, 128: {pedal: 6}}, [], False, False, False)
  CP.alternativeExperience = old.alternativeExperience & (ALWAYS_ON_LATERAL | BRAKE_PAUSES_LONG)
  return CP.as_reader()


def toggles(text, root):
  """The settings of the log for the code in the folder root. An Equinox setting this code has and the drive did not know yet is off, as it was
  in the car. Any other unknown name still stops the scene: that is a mistake in the code."""
  with open(os.path.join(root, SETTINGS), encoding="utf8") as f:
    known = re.findall(r"""^\s*toggles\["(equinox_\w+)"\]\s*=""", f.read(), re.M)
  return json.dumps({**dict.fromkeys(known, 0), **json.loads(text)})
