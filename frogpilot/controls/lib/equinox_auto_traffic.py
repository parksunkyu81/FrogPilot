#!/usr/bin/env python3
"""Equinox custom: Traffic, the closest step of the HUD's TR tile, goes on in a jam and off after it by itself (docs/equinox/auto_traffic_design.md).

Nothing tells the car that it is in a jam. It is worked out from the speed, the stops and the car ahead over the last minutes, so it comes
late: about 4 min into the jam, and off about 2 min after the last crawl.

  on    the last 4 min under 12 km/h on average, with 4 stops, and a car ahead most of the time
  off   the last 2 min over 35 km/h on average
  off   the ignition was off for more than 30 min since Traffic was last on

What the driver picks comes first: Traffic switched off by hand stays off until the road is free, and Traffic switched on by hand goes off only
after the car has been slow with it. The step from before comes back. The tile goes Standard, Relaxed, Traffic, so a step held only on the way
to Traffic does not count as that.

STATE holds when the car was last driven in Traffic, and the step from before.
"""
import json
import os
import threading

from collections import deque

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
STATE = "auto_traffic.json"

# frogpilotCarState.equinoxTrafficAuto: who changed Traffic last
DRIVER, JAM, CLEAR, NEW_DRIVE = range(4)
NOTICES = {
  JAM: ("Traffic 켜짐", "길이 막혀 앞차 거리를 줄입니다"),
  CLEAR: ("Traffic 꺼짐", "길이 풀려 원래 거리로 돌아갑니다"),
  NEW_DRIVE: ("Traffic 꺼짐", "새 주행이라 원래 거리로 시작합니다"),
}

STANDARD, RELAXED = 1, 2  # log.LongitudinalPersonality

# 78 drives, 40 h, up to 2026-12-31: on about once an hour, 82 % of the times in a real jam. 2 min under 15 km/h with 3 stops took red lights for
# a jam (61 %). Off: 19 % were jammed again within 5 min; 1 min over 30 km/h, as JamDetector has it, 45 %
ON_S, ON_KPH, ON_STOPS, ON_LEAD = 240, 12., 4, .7
OFF_S, OFF_KPH = 120, 35.
STOP_KPH = 3.
SLOW_KPH = 20.  # the last OFF_S under this: slow enough that a free road after it ends a Traffic switched on by hand

NEW_DRIVE_S = 30 * 60.
# The comma 3 starts most drives in July 2025 and gets the time 20-35 s later. Nothing is judged or stored before that
CLOCK_VALID = 1798675200.  # 2026-12-31
SAVE_S = 60.
STEP_S = 10.  # a step held shorter than this before Traffic was only on the way


def notice(reason):
  return NOTICES.get(reason, ("", ""))


def read_state(path):
  """(last driven in Traffic, the step before), None for what is not known"""
  try:
    with open(path, encoding="utf8") as f:
      state = json.load(f)
    seen, back = state.get("seen"), state.get("back")
    return (float(seen) if seen else None), (back if back in (STANDARD, RELAXED) else None)
  except (OSError, ValueError, TypeError, AttributeError):
    return None, None


def write_state(path, seen, back):
  def write():
    try:
      os.makedirs(os.path.dirname(path), exist_ok=True)
      with open(path + ".tmp", "w", encoding="utf8") as f:
        json.dump({"seen": round(seen), "back": back}, f)
      os.replace(path + ".tmp", path)
    except OSError:
      pass
  threading.Thread(target=write, daemon=True).start()  # card runs in real time


class EquinoxAutoTraffic:
  def __init__(self, traffic, path=None, save=write_state):
    self.path = path or os.path.join(LOG_DIR, STATE)
    self.save = save
    self.traffic = traffic
    self.reason = DRIVER

    self.seen, self.back = read_state(self.path) if traffic else (None, None)
    self.check_new_drive = traffic and self.seen is not None
    self.armed = traffic     # a free road ends it
    self.blocked = False     # the driver switched it off in this jam
    self.saved_at = None

    self.started_at = None
    self.sampled_at = None
    self.kph = deque(maxlen=ON_S)
    self.lead = deque(maxlen=ON_S)

    self.personality = None
    self.previous = None
    self.changed_at = 0.

  # *** the driver ***
  def driver(self, now, enabled):
    if enabled == self.traffic:
      return
    if enabled:
      passing = self.previous is not None and now - self.changed_at < STEP_S
      self.back = self.previous if passing else self.personality
    self.traffic = enabled
    self.reason = DRIVER
    self.check_new_drive = False
    self.armed = False
    self.blocked = not enabled
    self.saved_at = None

  # *** the road ***
  def mean(self, seconds):
    return sum(list(self.kph)[-seconds:]) / seconds if len(self.kph) >= seconds else None

  def jammed(self):
    mean = self.mean(ON_S)
    if mean is None or mean >= ON_KPH or sum(self.lead) < ON_LEAD * ON_S:
      return False
    kph = list(self.kph)
    return sum(a >= STOP_KPH > b for a, b in zip(kph, kph[1:], strict=False)) >= ON_STOPS

  def _change(self, reason):
    self.traffic = reason == JAM
    self.reason = reason
    self.check_new_drive = False
    self.armed = self.traffic
    self.saved_at = None
    if reason == JAM:
      self.back = self.personality
    return reason

  def _personality(self, now, personality):
    if personality not in (STANDARD, RELAXED) or personality == self.personality:  # 0 until selfdrived has spoken
      return
    self.previous, self.personality, self.changed_at = self.personality, personality, now

  def update(self, now, wall, v_ego, parked, lead, personality):
    """The reason when Traffic changes now, else DRIVER. self.traffic is the new state and self.back the step to go back to."""
    if self.started_at is None:
      self.started_at = now
    self._personality(now, personality)
    clock = wall >= CLOCK_VALID

    if self.check_new_drive and clock:
      self.check_new_drive = False
      if wall - (now - self.started_at) - self.seen > NEW_DRIVE_S:
        return self._change(NEW_DRIVE)

    if self.traffic and clock and not self.check_new_drive and (self.saved_at is None or now - self.saved_at >= SAVE_S):
      self.saved_at = now
      self.save(self.path, wall, self.back)

    if parked or (self.sampled_at is not None and now - self.sampled_at < 1.):
      return DRIVER
    self.sampled_at = now
    self.kph.append(max(float(v_ego), 0.) * 3.6)
    self.lead.append(bool(lead))

    mean = self.mean(OFF_S)
    if mean is None:
      return DRIVER
    if mean > OFF_KPH:
      self.blocked = False
      if self.traffic and self.armed:
        return self._change(CLEAR)
    elif mean < SLOW_KPH:
      self.armed = self.traffic
    if not self.traffic and not self.blocked and self.jammed():
      return self._change(JAM)
    return DRIVER
