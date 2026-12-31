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


# The phone app takes the turns from Kakao, but cameras, bumps and road limits from TMAP. Its TMAP part can stay silent for a
# whole drive while the link and the turns are fine (12-19, 12-26, 12-29 twice); it was back right after the app's sender had
# started anew. In the 54 drives where it worked (12-16..12-29) the first camera, bump or sign came within 0.50 km of the first
# packet. Later in a drive up to 7 km without one are normal, so only a drive without a single one counts.
NO_CAMERAS_M = 1000.
LIMIT_NONE_KPH = 30       # phoneRoadLimit while the phone sends none; a real 30 cannot be told from it
LIMIT_TRUST_S = 10.       # of packets, before a higher limit counts: it may be left from the drive before
INCIDENT_TYPE_MIN = 90    # camType from here on (accident, roadworks) comes from the app's own server, not from TMAP


class EquinoxNaviCameras:
  """Says that the phone is linked but its camera data is missing or stands still, and that it is there."""

  def __init__(self):
    self.last_t = None
    self.works = False     # TMAP has sent something in this drive
    self.told = False      # since the last long loss of the link
    self.told_once = False
    self.frozen = False
    self.dist = 0.         # driven with the link and without anything from TMAP
    self.linked_s = 0.
    self.silent_s = 0.

  def update(self, now, linked, v_ego, cam_type, section_dist, bump_dist, road_limit, frozen=False):
    """linked: a fresh packet is behind the equinoxNavi values. frozen: the phone keeps sending one old packet
    (equinox_navi_freeze). Returns "no_cameras" or "frozen", then "cameras" when they come, else None."""
    dt = 0. if self.last_t is None else min(max(now - self.last_t, 0.), 0.5)
    self.last_t = now
    if frozen:
      if self.frozen:
        return None
      # what TMAP sent before proves nothing any more: judge it anew once the packets change again
      self.frozen = self.told_once = True
      self.works = self.told = False
      self.dist = self.linked_s = self.silent_s = 0.
      return "frozen"
    self.frozen = False
    if self.works:
      return None
    if not linked:
      self.silent_s += dt
      if self.silent_s >= LOST_S:   # the app may be starting again: judge it anew, and say so if that did not help
        self.dist = self.linked_s = 0.
        self.told = False
      return None

    self.silent_s = 0.
    self.linked_s += dt
    self.dist += max(v_ego, 0.) * dt
    if 0 < cam_type < INCIDENT_TYPE_MIN or section_dist > 0 or bump_dist > 0 or \
       (road_limit > LIMIT_NONE_KPH and self.linked_s >= LIMIT_TRUST_S):
      self.works = True
      return "cameras" if self.told_once else None
    if not self.told and self.dist >= NO_CAMERAS_M:
      self.told = self.told_once = True
      return "no_cameras"
    return None
