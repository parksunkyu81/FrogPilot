"""The car's own steering and pedal code, loaded on this PC: controlsd.Controls and the GM CarController of one folder.

Nothing is copied: the files of the folder run as they are. Replaced is only what needs the comma 3: messages (the log gives them), params, the
hardware, the CAN packing, and two modules that are only read for one number or table. One process holds one version at a time (carcode.py).
"""
import io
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
import ingest
from config import CACHE, REPO

# what the replay really runs: an AI fix that changes another file cannot be confirmed by it (fix.py)
LIB = "frogpilot/controls/lib/"
FILES = ["selfdrive/controls/controlsd.py", "selfdrive/controls/lib/latcontrol.py", "selfdrive/controls/lib/latcontrol_torque.py", "selfdrive/controls/lib/longcontrol.py",
         "selfdrive/controls/lib/drive_helpers.py", "common/pid.py", LIB + "equinox_catch_up.py", LIB + "equinox_pedal_resume.py", LIB + "equinox_steer_cutoff.py",
         LIB + "equinox_turn_help.py", LIB + "equinox_atc.py", LIB + "equinox_desire.py", LIB + "neural_network_feedforward.py", "frogpilot/assets/nnff_models/CHEVROLET_EQUINOX_CC.json",
         "opendbc_repo/opendbc/car/gm/carcontroller.py", "opendbc_repo/opendbc/car/gm/values.py", "opendbc_repo/opendbc/car/gm/interface.py",
         "opendbc_repo/opendbc/car/lateral.py"]
NEEDED = ("selfdrive/controls", "selfdrive/locationd", "selfdrive/modeld/constants.py", "selfdrive/modeld/modeld.py", "common", "frogpilot/common", "frogpilot/controls", "frogpilot/assets/nnff_models",
          "opendbc_repo/opendbc/__init__.py", "opendbc_repo/opendbc/car", "opendbc_repo/opendbc/safety/__init__.py")
OLD = os.path.join(CACHE, "code")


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
  if not carcode.has_commit(rev):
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
  """{controlsd, CC, toggles_of}: the modules of the code in the folder root."""
  for name in [n for n in sys.modules if n.split(".")[0] in ("openpilot", "opendbc", "cereal")]:
    del sys.modules[name]
  sys.meta_path[:] = [f for f in sys.meta_path if not isinstance(f, carcode._Finder)]
  sys.meta_path.insert(0, carcode._Finder(root))

  schemas = ingest.schemas()
  messaging = _module("cereal.messaging")
  cereal = _module("cereal", **schemas, messaging=messaging)
  cereal.__path__ = []
  messaging.__dict__.update(log=schemas["log"], SubMaster=_mock, PubMaster=_mock, new_message=_mock, log_from_bytes=lambda data, _: data)
  sys.modules["openpilot"] = carcode._package("openpilot", [])
  sys.modules["opendbc"] = carcode._package("opendbc", [os.path.join(root, "opendbc_repo", "opendbc")])
  _module("opendbc.can", CANPacker=_mock, CANParser=_mock, CANDefine=_mock)
  _module("opendbc.can.parser", CANParser=_mock)
  _module("opendbc.can.packer", CANPacker=_mock)

  dt = {"DT_CTRL": .01, "DT_MDL": .05, "DT_HW": .5, "DT_DMON": .05}
  _module("openpilot.common.realtime", **dt, Priority=MagicMock(), Ratekeeper=_mock, config_realtime_process=lambda *a, **k: None, set_core_affinity=lambda *a, **k: None)
  for name in ("openpilot.common.params", "openpilot.common.params_pyx", "openpilot.common.swaglog", "openpilot.system", "openpilot.system.hardware", "openpilot.system.version"):
    sys.modules[name] = MagicMock()
  _module("openpilot.common.transformations.orientation", rot_from_euler=_rot_from_euler, euler_from_rot=_euler_from_rot)
  with open(os.path.join(root, "selfdrive/modeld/modeld.py"), encoding="utf8") as f:
    smooth = re.search(r"^LAT_SMOOTH_SECONDS\s*=\s*([\d.]+)", f.read(), re.M)
  _module("openpilot.selfdrive.modeld.modeld", LAT_SMOOTH_SECONDS=float(smooth[1]) if smooth else .1)

  # FrogPilot's settings come from the log; its helpers are asked for the steering model's file only
  import tomllib
  from pathlib import Path
  models = Path(root) / "frogpilot/assets/nnff_models"

  def substitutes():
    with open(os.path.join(root, "opendbc_repo/opendbc/car/torque_data/substitute.toml"), "rb") as f:
      return {k: v for k, v in tomllib.load(f).items() if k != "legend"}
  current = SimpleNamespace(toggles=None)
  common = carcode._package("openpilot.frogpilot.common", [])
  sys.modules[common.__name__] = common
  common.frogpilot_paths = _module("openpilot.frogpilot.common.frogpilot_paths", NNFF_MODELS_PATH=models)
  common.frogpilot_variables = _module("openpilot.frogpilot.common.frogpilot_variables", get_frogpilot_toggles=lambda sm=None: current.toggles)
  common.frogpilot_utilities = _module("openpilot.frogpilot.common.frogpilot_utilities", get_model_lat_smooth_seconds=lambda _: 0.,
                                       get_nnff_model_files=lambda: [f.stem for f in models.iterdir() if f.is_file()], get_nnff_substitutes=substitutes)

  # only the GM interface: the others are not needed and take a second to read
  import importlib
  interface = importlib.import_module("opendbc.car.gm.interface").CarInterface
  _module("opendbc.car.car_helpers", interfaces={"CHEVROLET_EQUINOX_CC": interface})
  controlsd = importlib.import_module("openpilot.selfdrive.controls.controlsd")
  sys.modules["openpilot.frogpilot.controls.lib.neural_network_feedforward"].open = lambda f, mode="r": open(f, mode, encoding="utf8")     # as on the comma 3
  return SimpleNamespace(root=root, controlsd=controlsd, interface=interface, schemas=schemas, current=current)


def toggles(text, root):
  """The settings of the log for the code in the folder root. An Equinox setting this code has and the drive did not know yet is off, as it was
  in the car. Any other unknown name still stops the scene: that is a mistake in the code."""
  with open(os.path.join(root, "frogpilot/common/frogpilot_variables.py"), encoding="utf8") as f:
    known = re.findall(r"^\s*toggle\.(equinox_\w+)\s*=", f.read(), re.M)
  return SimpleNamespace(**{**dict.fromkeys(known, 0), **json.loads(text)})
