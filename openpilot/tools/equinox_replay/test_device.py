"""python test_device.py: what the comma 3 is asked before anything is read from it (device.py). No comma 3 needed."""
import os
import re

import device
import turn_memory
from config import REPO


def test_openpilot_still_writes_what_is_asked_for():
  """IsOnroad was gone with 1.0: the comma 3 was not recognised, and the looks for a driven car said "parked" for ever."""
  with open(os.path.join(REPO, "openpilot/common/params_keys.h"), encoding="utf8") as f:
    keys = set(re.findall(r'\{"(\w+)",', f.read()))
  asked = re.findall(r"/data/params/d/(\w+)", device.PARKED + device.ASK) + re.findall(r'P \+ "/(\w+)"', turn_memory.READ)
  assert "IsOffroad" in asked and set(asked) <= keys, set(asked) - keys


if __name__ == "__main__":
  tests = [f for name, f in list(globals().items()) if name.startswith("test_")]
  for f in tests:
    f()
  print(f"{len(tests)} passed")
