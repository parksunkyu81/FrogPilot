"""Equinox custom: bring the car to the middle of its lane, slowly (docs/equinox/lane_centre_design.md).

On the drives of 2026-12-25..31 the car kept 13.7 cm left of the lane's middle on straight roads (19.4 left in left bends, 4.1 right in right
bends), with the comma 3's lens nearly in the middle of the car. The driving model has its own place in the lane and pulls the car back to it
by about 0.25 m/s2 for every meter, at any speed over 40 km/h. So 0.03-0.045 m/s2 of steady lateral acceleration moves the car those 13 cm.

This works that small acceleration out from where the lane lines are, over about 20 s, and controlsd adds it to the model's curvature. In a
simulation with that model a fixed value left the drives 9 cm to either side, this 2 cm. Slow and small is what makes it safe: a line seen
40 cm wrong for 20 s moves the car 10-16 cm, where a quick correction follows it for 33-38 cm.

The car cuts to the inside of bends, so in right bends it is already right of the middle and nothing is added there.

Signs as in the model and the curvature of this car: right is positive. offset > 0: the car is left of the middle.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL, DT_MDL

OFF, HALF, ON = range(3)           # EquinoxLaneCentre
LIMIT = {HALF: .0165, ON: .06}     # m/s2 to the right. About 5-7 cm and 16-26 cm
LEFT_LIMIT = .0055                 # to the left, about 2 cm: no drive kept right of the middle. So lines seen wrong for however long leave the
                                   # car between 16 cm left and about 10 cm right

GAIN = .0125                       # m/s2 per m and second: about 20 s with the model's .25 m/s2 per m
OFFSET_MAX = .3                    # m, more than this counts as this
SMOOTH_S = 1.
RISE, FALL = .01, .03              # m/s2 per second, both far too little to feel

SPEED_BP = [35. / 3.6, 45. / 3.6]
RIGHT_BEND_BP = [.0002, .0007]     # 1/m. Full on the straight, nothing from a radius of about 1400 m
STRAIGHT = .0005                   # 1/m, measured only on roads straighter than this

LINE_PROB = .6
LANE_WIDTH = (2.7, 4.1)            # m
SIGNAL_WAIT_S = 5.                 # after the blinker, a lane change or a turn, before measuring again
HAND_WAIT_S = 3.
LINES_LOST_S = 10.                 # so long without both lines the last value is given up

# equinoxLaneCentre.state
STATE_OFF, STATE_MEASURING, STATE_HOLDING, STATE_PAUSED = range(4)


class EquinoxLaneCentre:
  def __init__(self):
    self.learned = 0.              # m/s2, kept while the steering is off, gone with the drive: a comma 3 fixed anew starts anew
    self.accel = 0.                # m/s2, what is added now
    self.offset = 0.               # m, smoothed
    self.bend = 0.                 # 1/m, the model's curvature, smoothed
    self.measured = False
    self.since_signal = 0.
    self.since_hand = 0.
    self.since_lines = LINES_LOST_S
    self.state = STATE_OFF

  @staticmethod
  def lane_offset(model, lens):
    """The car's distance from the lane's middle, left positive, or None without two good lines. lens: how far right of the car's middle the
    lens is."""
    if len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or min(model.laneLineProbs[1], model.laneLineProbs[2]) <= LINE_PROB:
      return None
    left, right = model.laneLines[1].y[0], model.laneLines[2].y[0]
    if not LANE_WIDTH[0] < right - left < LANE_WIDTH[1]:      # not true for a NaN either
      return None
    return (left + right) / 2. + lens

  def update(self, mode, lens, lat_active, v_ego, hand, signal, model, new_frame, model_alive):
    """Every control step. hand: the driver steers. signal: a blinker, a lane change or a turn. Returns the curvature to add."""
    self.since_signal = 0. if signal else self.since_signal + DT_CTRL
    self.since_hand = 0. if hand else self.since_hand + DT_CTRL
    self.since_lines += DT_CTRL

    limit = LIMIT.get(mode, 0.)
    if limit == 0.:
      self.learned = 0.
    self.learned = float(np.clip(self.learned, -min(limit, LEFT_LIMIT), limit))

    if new_frame and model_alive:
      self._frame(limit, lens, lat_active, v_ego, model)

    if limit == 0. or not lat_active:
      self.accel = 0.
      self.measured = False
      self.state = STATE_OFF
      return 0.

    paused = signal or hand or not model_alive or self.since_lines > LINES_LOST_S
    target = 0.
    if not paused:
      target = self.learned * float(np.interp(v_ego, SPEED_BP, [0., 1.]))
      if target > 0.:
        target *= float(np.interp(self.bend, RIGHT_BEND_BP, [1., 0.]))

    rate = (RISE if abs(target) > abs(self.accel) and target * self.accel >= 0. else FALL) * DT_CTRL
    self.accel += float(np.clip(target - self.accel, -rate, rate))
    self.state = STATE_PAUSED if paused else STATE_MEASURING if self.measured else STATE_HOLDING
    return self.accel / max(v_ego, SPEED_BP[0]) ** 2

  def _frame(self, limit, lens, lat_active, v_ego, model):
    curvature = float(model.action.desiredCurvature)
    if math.isfinite(curvature):
      self.bend += (curvature - self.bend) * DT_MDL / SMOOTH_S

    offset = self.lane_offset(model, lens)
    if offset is not None:
      self.since_lines = 0.

    was_measured = self.measured
    self.measured = (limit > 0. and lat_active and offset is not None and v_ego >= SPEED_BP[1] and abs(self.bend) < STRAIGHT and
                     self.since_signal > SIGNAL_WAIT_S and self.since_hand > HAND_WAIT_S)
    if not self.measured:
      return
    offset = float(np.clip(offset, -OFFSET_MAX, OFFSET_MAX))
    self.offset = offset if not was_measured else self.offset + (offset - self.offset) * DT_MDL / SMOOTH_S
    self.learned = float(np.clip(self.learned + GAIN * self.offset * DT_MDL, -min(limit, LEFT_LIMIT), limit))
