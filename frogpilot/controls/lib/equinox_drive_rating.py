#!/usr/bin/env python3
"""Equinox custom: the driver's rating of a drive on openpilot, 1 to 5 stars, given on the comma 3 in P.

The screen writes it (frogpilot/ui/equinox_drive_rating.h) to /data/log/equinox/ratings.jsonl, one line per tap. Here it is read, for the PC
replay (tools/equinox_replay/rating.py) and the AI analysis. Nothing in the car drives by it.

A drive without a rating is not rated, and never a bad one.
"""
import json

RATINGS = "ratings.jsonl"
LOW, HIGH = 2, 4        # stars: up to LOW is a bad drive, from HIGH on a good one
WENT_ON_KM = 1.0        # rated at a stop on the way, and driven on this much further


def parse(lines):
  """{route: {"route", "stars", "time", "km"}}, the last line of a route counts. stars 0: taken back. A line that is cut off is left out."""
  found = {}
  for line in lines:
    try:
      d = json.loads(line)
      stars = d["stars"]
      if isinstance(d["route"], str) and type(stars) is int and 0 <= stars <= 5:
        found[d["route"]] = {"route": d["route"], "stars": stars, "time": d["time"] + 0, "km": d["km"] + 0}
    except (ValueError, KeyError, TypeError):
      continue
  return found


def merge(here, there):
  """What the PC has and what the comma 3 has now. The comma 3's word counts; what it no longer has is kept."""
  return {**here, **there}


def dump(found):
  return "".join(json.dumps(found[route]) + "\n" for route in sorted(found))


def of_drive(found, route, km=None):
  """The rating of a drive, or None: not rated. km: how long the drive was in the end.
  part: it was given on the way, and is about the first km of the drive only."""
  d = found.get(route)
  if d is None or d["stars"] == 0:
    return None
  return {"stars": d["stars"], "time": d["time"], "km": d["km"], "part": km is not None and km - d["km"] >= WENT_ON_KM}
