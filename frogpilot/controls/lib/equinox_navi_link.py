"""Equinox custom: says on the screen that the TmapNDA phone link dropped while driving, and that it is back.

Without the link the ATC slowdown and the camera slowdown stop without a word (12-23: 286 s at up to 57 km/h).
Short drops are common and come back by themselves (12-11..12-23: 150 drops of 6 s or more, 24 of 10 s or more),
so only LOST_S of silence counts. A drive that never had the link says nothing: the app may be left off on purpose.
"""

LOST_S = 10.      # no packet for this long
LINKED_S = 3.     # a packet this fresh: linked
BACK_CONFIRM_S = 3. # packets have been coming for this long
MIN_SPEED = 1.    # m/s, a loss while standing is told when the car moves


class EquinoxNaviLink:
  def __init__(self):
    self.was_linked = False
    self.told = False
    self.linked_since = None
    self.last_packet = 0.

  def update(self, now, recv_time, packet_age, v_ego):
    """now and recv_time (of equinoxNavi) on one monotonic clock, packet_age its lastPacketAgeS (-1: none yet).
    Returns "lost" or "back" once each, else None."""
    if recv_time <= 0. or packet_age < 0.:
      # equinox_nda restarted (no packet since) counts on from the last message with one
      age = now - self.last_packet if self.was_linked else None
    else:
      age = packet_age + max(now - recv_time, 0.)
      self.last_packet = now - age
    if age is None:
      return None

    if age < LINKED_S:
      self.was_linked = True
      if self.linked_since is None:
        self.linked_since = now
      if self.told and now - age - self.linked_since >= BACK_CONFIRM_S:
        self.told = False
        return "back"
    else:
      self.linked_since = None
      if self.was_linked and not self.told and age >= LOST_S and v_ego > MIN_SPEED:
        self.told = True
        return "lost"
    return None
