"""Equinox custom: the diesel particulate filter for the HUD and its two voices.

Whether the engine is burning the filter clean is on the CAN (0x1A1, EquinoxDpfRegen, 40 Hz; seen on the three
regenerations of 2026-12-21, 24 and 25). How full the filter is, is not: the engine only tells it when asked over OBD
(service 0x22, 0x336A, % of the level that starts a regeneration). So it is asked once at start-up, and later answers
are the ones an OBD device in the car asks for. While driving nothing is sent.

How long a regeneration still takes the car does not tell either: what is left is the usual length less the time gone.
"""
import math

from opendbc.car.carlog import carlog
from opendbc.car.isotp_parallel_query import IsoTpParallelQuery

from openpilot.frogpilot.selfdrive.controls.lib import equinox_auto_switch

ECM_ADDR = 0x7E0
SOOT_REQUEST = b"\x22\x33\x6a"
SOOT_RESPONSE = b"\x62\x33\x6a"
SOOT_ATTEMPTS = 3
SOOT_TIMEOUT = 0.2  # s for each attempt

# equinoxDpfRegen
UNKNOWN, OFF, REGENERATING = range(3)

DEBOUNCE = 1.  # s the bit has to hold its new value
LOST_TIME = 10.  # s without the bit before the state is unknown
# The engine keeps saying about 90 % for exactly 3 min after a regeneration, then the new value (2 of 2 seen)
SOOT_SETTLE_TIME = 185.

# The mean of the five logged ones, 476-576 s, all of them to their end (2026-12-16..29)
REGEN_LENGTH = 510.
LEFT_UNKNOWN = -1
# The notice "재생이 가까워졌습니다", once after start-up. Three regenerations with the % known began at 95-97 %. Told at the start of a drive,
# 91-93 % was 2-6 km before one, but 80-87 % anything from 1 to 71 km, and once it fell back to 68 %: no notice for that.
NEAR_PCT = 90
NEAR_AT_S = 8.  # s into the drive, after the start-up alert


def minutes_left(regen_time) -> int:
  """Whole minutes a regeneration still takes, begun ones count. 0: it should have been over, any moment now."""
  return max(math.ceil((REGEN_LENGTH - regen_time) / 60.), 0)


def query_soot(can_recv, can_send) -> int:
  """Ask the engine once at start-up, while the panda still allows OBD questions. %, 0 when there is no answer."""
  try:
    for _ in range(SOOT_ATTEMPTS):
      query = IsoTpParallelQuery(can_send, can_recv, 0, [ECM_ADDR], [SOOT_REQUEST], [SOOT_RESPONSE],
                                 response_pending_timeout=SOOT_TIMEOUT)
      answer = query.get_data(SOOT_TIMEOUT, total_timeout=2 * SOOT_TIMEOUT).get((ECM_ADDR, None))
      if answer:
        return valid_soot(answer[0])
  except Exception:
    carlog.exception("Equinox DPF: the start-up question failed")
  return 0


def valid_soot(value) -> int:
  # 0 stands for unknown everywhere, so an empty filter counts as 1 %
  return max(int(value), 1) if 0 <= value <= 100 else 0


class EquinoxDpf:
  def __init__(self):
    self.state = UNKNOWN
    self.soot = 0
    self.regen_time = 0.
    self.regen_left = LEFT_UNKNOWN  # min
    self.trip_time = 0.  # s of regeneration in this drive, all of them together

    self.past_time = 0.
    self.changed_at = None
    self.regen_start = 0.
    self.start_seen = False
    self.seen_at = None
    self.settled_at = None

  def update(self, now, regen, soot):
    """regen: UNKNOWN / OFF / REGENERATING as on the CAN now, soot: % just heard, 0 none"""
    if regen == UNKNOWN:
      self.changed_at = None
      if self.seen_at is not None and now - self.seen_at > LOST_TIME:
        self.state = UNKNOWN
    else:
      self.seen_at = now
      if regen == self.state:
        self.changed_at = None
      else:
        if self.changed_at is None:
          self.changed_at = now
        if now - self.changed_at >= DEBOUNCE:
          if regen == REGENERATING:
            self.regen_start = self.changed_at
            self.start_seen = self.state == OFF  # else it was on before it was first seen, nobody knows since when
          elif self.state == REGENERATING:
            self.settled_at = now + SOOT_SETTLE_TIME
          self.state = regen
          self.changed_at = None

    if self.state == REGENERATING:
      # The value from before means nothing any more
      self.soot = 0
      self.regen_time = now - self.regen_start
      self.regen_left = minutes_left(self.regen_time) if self.start_seen else LEFT_UNKNOWN
      self.trip_time = self.past_time + self.regen_time
    else:
      self.regen_time = 0.
      self.regen_left = LEFT_UNKNOWN
      self.past_time = self.trip_time
      if 0 < soot <= 100 and (self.settled_at is None or now >= self.settled_at):
        self.soot = soot


class EquinoxDpfNotices:
  """What to tell, in any gear: "start" and "end" of a regeneration, and once after start-up "near"."""
  def __init__(self, notices_before=0):
    self.regen = UNKNOWN
    self.near_at = NEAR_AT_S + notices_before * equinox_auto_switch.TELL_GAP_S   # those of equinox_auto_switch.py come first
    self.near_done = False

  def update(self, t, regen, soot, engine_rpm):
    """t: s into the drive. Nothing for a regeneration already on when first seen, nor for one that only stops because the engine does."""
    told = None
    if self.regen == OFF and regen == REGENERATING:
      told = "start"
    elif self.regen == REGENERATING and regen == OFF and engine_rpm > 0:
      told = "end"
    self.regen = regen
    if not self.near_done and t >= self.near_at:
      self.near_done = True
      if regen != REGENERATING and soot >= NEAR_PCT:
        told = told or "near"
    return told
