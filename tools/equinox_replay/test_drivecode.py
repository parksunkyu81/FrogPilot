"""python test_drivecode.py: a drive made before a setting existed can be driven again (drivecode.toggles). No logs."""
import json
import os
import tempfile

import drivecode
from config import REPO


def test_settings_newer_than_the_drive_are_off():
  q = drivecode.toggles(json.dumps({"steerKp": 1.}), REPO)
  assert q.steerKp == 1. and q.equinox_lane_centre == 0 and q.equinox_lens_offset == 0


def test_the_drive_s_own_settings_stay():
  q = drivecode.toggles(json.dumps({"equinox_lane_centre": 2, "equinox_lens_offset": -.05}), REPO)
  assert (q.equinox_lane_centre, q.equinox_lens_offset) == (2, -.05)


def test_a_wrong_name_is_still_an_error():
  with tempfile.TemporaryDirectory() as root:
    os.makedirs(os.path.join(root, "frogpilot/common"))
    with open(os.path.join(root, "frogpilot/common/frogpilot_variables.py"), "w", encoding="utf8") as f:
      f.write("class V:\n  def update(self, toggle):\n    toggle.equinox_new = self.get_value('EquinoxNew')\n")
    q = drivecode.toggles("{}", root)
  assert q.equinox_new == 0
  assert not hasattr(q, "equinox_mew") and not hasattr(q, "steerKp")


if __name__ == "__main__":
  for name, f in list(globals().items()):
    if name.startswith("test_"):
      f()
      print("ok", name)
