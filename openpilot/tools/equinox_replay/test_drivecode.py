"""python test_drivecode.py: a drive made before a setting existed can be driven again (drivecode.toggles). No logs."""
import json
import os
import tempfile
from types import SimpleNamespace

import drivecode
from config import REPO


def read(text):
  return SimpleNamespace(**json.loads(text))


def test_settings_newer_than_the_drive_are_off():
  q = read(drivecode.toggles(json.dumps({"steerKp": 1.}), REPO))
  assert q.steerKp == 1. and q.equinox_lane_centre == 0 and q.equinox_lens_offset == 0


def test_the_drive_s_own_settings_stay():
  q = read(drivecode.toggles(json.dumps({"equinox_lane_centre": 2, "equinox_lens_offset": -.05}), REPO))
  assert (q.equinox_lane_centre, q.equinox_lens_offset) == (2, -.05)


def test_a_wrong_name_is_still_an_error():
  with tempfile.TemporaryDirectory() as root:
    os.makedirs(os.path.join(root, "openpilot/frogpilot/common"))
    with open(os.path.join(root, drivecode.SETTINGS), "w", encoding="utf8") as f:
      f.write("def update(toggles):\n  toggles[\"equinox_new\"] = get_value('EquinoxNew')\n")
    q = read(drivecode.toggles("{}", root))
  assert q.equinox_new == 0
  assert not hasattr(q, "equinox_mew") and not hasattr(q, "steerKp")


if __name__ == "__main__":
  for name, f in list(globals().items()):
    if name.startswith("test_"):
      f()
      print("ok", name)
