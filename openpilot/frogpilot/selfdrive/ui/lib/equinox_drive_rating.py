"""Equinox custom: how satisfied the driver was with a drive on openpilot, 1 to 5 stars, given in the trip summary in P.

One line per tap in /data/log/equinox/ratings.jsonl, the last line of a route counts:

  {"route": "0000004c--f6b74c3d9a", "stars": 4, "time": 1798700000, "km": 12.3}

stars 0: taken back. km: how far the drive had come. time: the comma 3's clock, which can be wrong (equinox_trip_history.py): the route is what
matches a rating to its drive. The file is equinox-custom's, and its tools read it.
"""
import json
import os
import time

from openpilot.common.swaglog import cloudlog

from openpilot.frogpilot.selfdrive.controls.lib.equinox_trip_history import LOG_DIR

RATINGS = "ratings.jsonl"


def read(route, folder=LOG_DIR):
  """0: not rated."""
  stars = 0
  try:
    with open(os.path.join(folder, RATINGS), encoding="utf8", errors="replace") as f:
      for line in f:
        try:
          d = json.loads(line)
          if route and d["route"] == route and d["stars"] in range(6):
            stars = d["stars"]
        except (ValueError, KeyError, TypeError):
          continue                # cut off by a loss of power
  except OSError:
    pass
  return stars


def save(route, stars, km, folder=LOG_DIR):
  """False: not on the disk."""
  if not route or stars not in range(6):
    return False
  line = json.dumps({"route": route, "stars": stars, "time": int(time.time()), "km": round(km, 1)})
  try:
    os.makedirs(folder, exist_ok=True)
    # In front of the line, too: the one before may have been cut off
    with open(os.path.join(folder, RATINGS), "a", encoding="utf8") as f:
      f.write("\n" + line + "\n")
      f.flush()
      os.fsync(f.fileno())
  except OSError:
    cloudlog.exception("equinox_drive_rating")
    return False
  return True
