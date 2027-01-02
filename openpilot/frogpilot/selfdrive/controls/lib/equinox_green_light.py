"""Equinox custom: "출발하세요", when the light the car stopped for turns green (FrogPilot 0.9.7's green light alert)."""
LOOKAHEAD_S = 6.
MOVING_MS = 5.               # the driving model plans this speed by then
# On 12-17/21/22 (6.8 h, checked against the road camera) FrogPilot's 0.35 s spoke twice at a red light, 0.5 s at neither
GREEN_TIME_S = 0.5


class EquinoxGreenLight:
  def __init__(self):
    self._reset()

  def _reset(self):
    self.green_time = 0.
    self.stopped_for_light = False
    self.turn_green = False

  def update(self, dt, waiting, planned_speed, signal_on, red_light):
    """waiting: standing in a driving gear with no car ahead. planned_speed: the model's in LOOKAHEAD_S. True while the alert is up."""
    if not waiting:
      self._reset()
      return False
    moving = planned_speed >= MOVING_MS
    self.green_time = self.green_time + dt if moving else 0.
    # Waiting to turn, the green for straight on is not the driver's cue. Quiet for the whole of that green, so that switching the
    # signal off does not bring a late voice
    self.turn_green = moving and (signal_on or self.turn_green)
    told = self.green_time >= GREEN_TIME_S - 1e-6 and self.stopped_for_light and not self.turn_green
    self.stopped_for_light |= bool(red_light)
    return told
