"""Equinox custom: says on the screen that the TmapNDA phone link dropped while driving or never came, and that it is there
(again).

Without the link the ATC slowdown and the camera slowdown stop without a word (12-23: 286 s at up to 57 km/h).
Short drops are common and come back by themselves (12-11..12-23: 150 drops of 6 s or more, 24 of 10 s or more),
so only LOST_S of silence counts, and only once equinox_nda has tried to get the phone back (equinox_navi_reconnect).
"""
from openpilot.frogpilot.system.equinox_navi_reconnect import FAILED

LOST_S = 10.      # no packet for this long
NEVER_S = 30.     # no packet since the drive began: the car's router needs its time to start
GIVE_UP_S = 30.   # told this long after LOST_S / NEVER_S at the latest, whatever equinox_nda is still trying
NAVI_STALE_S = 2. # equinox_nda itself has stopped: nobody is trying
LINKED_S = 3.     # a packet this fresh: linked
BACK_CONFIRM_S = 3. # packets have been coming for this long
MIN_SPEED = 1.    # m/s, a loss while standing is told when the car moves


class EquinoxNaviLink:
  def __init__(self):
    self.start = None
    self.was_linked = False
    self.told = None      # "lost" or "none", until the link is there
    self.linked_since = None
    self.last_packet = 0.

  def update(self, now, recv_time, packet_age, v_ego, retry):
    """now and recv_time (of equinoxNavi) on one monotonic clock, packet_age its lastPacketAgeS (-1: none yet), retry
    its linkRetry. Returns "lost" (it was there) or "none" (not once in this drive), then "back" or "linked", once
    each, else None."""
    if self.start is None:
      self.start = now
    if recv_time <= 0. or packet_age < 0.:
      # equinox_nda restarted (no packet since) counts on from the last message with one
      age = now - self.last_packet if self.was_linked else None
    else:
      age = packet_age + max(now - recv_time, 0.)
      self.last_packet = now - age

    if age is not None and age < LINKED_S:
      self.was_linked = True
      if self.linked_since is None:
        self.linked_since = now
      if self.told is not None and now - age - self.linked_since >= BACK_CONFIRM_S:
        told, self.told = self.told, None
        return "back" if told == "lost" else "linked"
      return None

    self.linked_since = None
    # a packet from before this drive is no link of this drive
    silent, limit = (age, LOST_S) if self.was_linked else (now - self.start, NEVER_S)
    tried = retry == FAILED or now - recv_time > NAVI_STALE_S or silent >= limit + GIVE_UP_S
    if self.told is None and silent >= limit and tried and v_ego > MIN_SPEED:
      self.told = "lost" if self.was_linked else "none"
      return self.told
    return None
