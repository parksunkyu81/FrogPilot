"""The moments at the limit of the steering force, driven again whenever the car's code has changed: is it still the limit?

  same   the force is at its maximum with the code of now, too; or the replay cannot tell
  gone   the problem does not happen any more, however strong the car answers (rerun.py)
  eased  the problem is still there with force to spare: now it is one for the code

The program does this by itself in the background, after the logs. It works in small groups and lets the owner's own work go first.
The other reasons of causes.py are not driven again: what the driver, the navigation and the road did is the same with any code.
"""
import json
import os
import sys
import threading
import time

import numpy as np

import carcode
import causes
import drivecode
import rerun
from config import CACHE

STORE = os.path.join(CACHE, "rerun", "limits.json")
GROUP = 8                   # scenes at once: 20 to 30 s
SPARE = .85                 # mean steering force (1 is the maximum) around the fault: above it with the old code, below it with the new one


def read():
  """{moment: {state, text, code, since}}. since: when it became this state."""
  try:
    with open(STORE, encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


def write(data):
  os.makedirs(os.path.dirname(STORE), exist_ok=True)
  with open(STORE + ".tmp", "w", encoding="utf8") as f:
    json.dump(data, f, ensure_ascii=False)
  os.replace(STORE + ".tmp", STORE)


def code():
  """The code of now, and the version of the rules it is asked with."""
  return f"{drivecode.code_id(drivecode.folder(carcode.NOW))}-{rerun.VERSION}"


def _at_limit(got):
  return bool(got.get("cause")) and got["cause"][0] == "force"


def _force(m, got):
  """How much of the steering force the car gave, from 1 s before the fault to its end."""
  t = np.array(got["series"]["t"])
  return float(np.abs(np.array(got["series"]["torque"]))[(t >= m["from"] - 1.) & (t <= m["to"])].mean())


def check(moments):
  """{moment: (state, text)} with the code of now."""
  out, open_ = {}, []
  for m, c in zip(moments, rerun.run_all([(m, carcode.NOW, False) for m in moments]), strict=True):
    got = rerun.load(m, c) or {}
    if "variants" not in got or _at_limit(got):
      out[m["key"]] = "same", got.get("failed", "")
    else:
      open_.append((m, c))
  # Something is different. Only a scene that the drive's own code does bring to the limit in the replay can tell.
  for (m, c), r in zip(open_, rerun.with_code([m for m, _ in open_]) if open_ else [], strict=True):
    own = rerun.load(m, drivecode.code_id(drivecode.folder(m["git"]))) if carcode.has_commit(m["git"] or "-") and not carcode.is_old(m["git"]) else None
    before = own if own and "variants" in own else None
    state, text = "same", r["text"]
    if before and _at_limit(before):
      if r["state"] == "fixed":
        state = "gone"
      elif r["now"] and r["state"] in ("still", "driver"):
        # a value that only just crossed a limit of causes.py is no change
        was, now = _force(m, before), _force(m, rerun.load(m, c))
        if was > SPARE > now:
          state, text = "eased", f"{text}. 조향 힘 {was:.2f} → {now:.2f} (최대 1)"
    out[m["key"]] = state, text
  return out


class Limits:
  """moments(): the moments to look after. busy(): something the owner waits for is running. changed(): the list is another one now."""
  def __init__(self, moments, busy, changed):
    self.moments, self.busy, self.changed = moments, busy, changed
    self.state = {"busy": False, "done": 0, "total": 0, "error": None}
    self.wake = threading.Event()

  def start(self):
    threading.Thread(target=self.watch, daemon=True).start()

  def watch(self):
    while True:
      self.wake.wait()
      self.wake.clear()
      try:
        self.once()
      except Exception as e:
        self.state["error"] = str(e) if isinstance(e, rerun.Unavailable) else repr(e)[:300]
        print(f"limits: {e!r}", file=sys.stderr)
      finally:
        self.state["busy"] = False

  def once(self):
    while True:
      while self.busy():
        time.sleep(1.)
      now, data, moments = code(), read(), self.moments()
      todo = [m for m in moments if data.get(m["key"], {}).get("code") != now]
      if not todo:
        return
      self.state.update(busy=True, error=None, done=len(moments) - len(todo), total=len(moments))
      found = check(sorted(todo, key=lambda m: -(m["start"] or 0))[:GROUP])
      if code() != now:
        continue                                   # changed meanwhile
      for key, (state, text) in found.items():
        old = data.get(key, {})
        data[key] = {"state": state, "text": text, "code": now, "since": old["since"] if old.get("state") == state else time.time()}
      write(data)
      if any(state != "same" for state, _ in found.values()):
        self.changed()


def watched(found):
  """From the sorted list (cases.sort): what is, or without the last look would be, at the limit of the force."""
  return [{**m, "kind": p["id"], "title": p["title"]} for p in found if p["id"] in causes.FORCE for m in p["moments"] + p["aside"] if m.get("reason") == "force"]
