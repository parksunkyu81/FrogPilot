"""Equinox custom: tells that the phone keeps sending one old packet (used by equinox_nda).

TmapNDA repeats its last payload twice a second, and only the TMAP SDK's callback renews it. When that callback stops, the
packets keep coming and the link looks healthy, but the camera, the section and the distance left all stand still
(12-31 19:08: 9 minutes and 6.4 km inside a section limit that had long ended, no camera shown, not a word).

So the car's own way counts: FROZEN_M driven with packets coming and none of MOVING_KEYS changed. The packet's age proves
nothing here, and neither would a counter or a clock in the payload while the position in it stands still.
"""
FROZEN_M = 300.
LINK_TIMEOUT_S = 6.   # as equinox_nda: without packets it is a lost link, not a frozen payload

# What has to change while the car moves: the phone's position and every distance in the payload
MOVING_KEYS = ("latitude", "longitude", "nSdiDist", "nSdiBlockDist", "nSdiPlusDist", "nGoPosDist", "nTBTDist")
TBT_NONE_M = 9999     # nTBTDist without a turn ahead


def moving_values(apilot):
  """The values of MOVING_KEYS, or None when the payload has none that could change (nothing to judge)."""
  values = tuple(apilot.get(k) for k in MOVING_KEYS)
  return values if any(v not in (None, 0, "0", "", TBT_NONE_M) for v in values) else None


class NaviFreeze:
  def __init__(self):
    self.frozen = False
    self.dist = 0.          # driven since a value last changed
    self.values = None
    self.packet_t = None
    self.last_t = None

  def update(self, now, apilot, v_ego):
    """apilot: the payload of a packet that came since the last call, else None. Returns "frozen" and "moving" when that
    changes, else None."""
    dt = 0. if self.last_t is None else min(max(now - self.last_t, 0.), 0.5)
    self.last_t = now
    if isinstance(apilot, dict):
      self.packet_t = now
      values = moving_values(apilot)
      if values is None or values != self.values:
        self.values = values
        return self._reset()
    if self.packet_t is None or now - self.packet_t > LINK_TIMEOUT_S:
      self.values = None
      return self._reset()
    if self.values is None:
      return None

    self.dist += max(v_ego, 0.) * dt
    if not self.frozen and self.dist >= FROZEN_M:
      self.frozen = True
      return "frozen"
    return None

  def wrong(self, now, last_rx, last_data):
    """No camera of the phone counts now: one old packet again and again, or packets keep coming (last_rx) but none that
    can be read (last_data, 0 none yet: the app is still starting)."""
    return self.frozen or (last_data > 0. and now - last_rx <= LINK_TIMEOUT_S < now - last_data)

  def _reset(self):
    self.dist = 0.
    was, self.frozen = self.frozen, False
    return "moving" if was else None
