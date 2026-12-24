"""Equinox custom: switch the steering off a little before minSteerSpeed while the car is slowing.

The EPS faults when a steering request is still standing under about 10 km/h. 2026-12-24 evening drives: of 90 steering
releases near 10 km/h, the 9 whose release reached the bus 70-100 ms after the last torque gave all 3 faults, one of them
permanent (the wheels were at 9.33 km/h by then). The carcontroller now sends the release within about 30 ms
(EQUINOX_RELEASE_FRAMES); this makes room for the rest of the delay, so the release arrives above minSteerSpeed.
"""
RELEASE_LEAD_S = 0.1              # decision to the EPS, with room for a skipped frame
MAX_LEAD_SPEED = 2. / 3.6         # m/s, never further than this above minSteerSpeed


class EquinoxSteerCutoff:
  def __init__(self, min_steer_speed):
    self.min_steer_speed = float(min_steer_speed)
    self.off = False

  def update(self, v_ego, a_ego):
    """True while the steering has to be off for speed. Once off early it stays off until the car stops slowing, so it
    does not switch on and off around the limit."""
    lead = min(max(-a_ego, 0.) * RELEASE_LEAD_S, MAX_LEAD_SPEED)
    if v_ego <= self.min_steer_speed + lead:
      self.off = True
    elif a_ego >= 0. or v_ego > self.min_steer_speed + MAX_LEAD_SPEED:
      self.off = False
    return self.off
