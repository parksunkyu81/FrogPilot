"""Equinox custom: a filter that keeps the steering command from feeding the highway sway.

At 90-100 km/h a bump can set the wheel swinging left and right 1.3-1.5 times a second, for 1-2.5 s. On 2026-12-30 and 2027-01-01 (8 sways)
the steering output pushed the way the wheel was already moving in every one of them: the command answers the swing, and the torque rate limit
makes that answer late. In a simulation the same bumps without the swing in the torque left a quarter of the sway.

So the command answers less around 1.1 Hz, under half as much from 0.6 to 2.1 Hz. Slower steering (bends, lane changes, a steady push) gets
through up to 0.4 s later, so a sudden large command is weaker than asked for about a second. Nothing changes under 80 km/h.

Simulated with the car's code and wheel models fitted over 90 km/h, on 8 sways not used to choose the values: peak -43 %, and -46 % with a
wheel that swings slower than measured (1.2 Hz). The path in bends stays within 3 cm and in lane changes within 5 cm of the one without the
filter, and a push to the side leaves no more weaving. The first swing after a bump stays. A first version at 1.3 Hz and narrower took 25 %,
and 1 % with the slow wheel. Weakening the error response as well moved the path by 11-13 cm. Not driven yet.
"""
import math

import numpy as np

FREQ = 1.1                # Hz
LEFT = .15                # the part of the command left at FREQ
DAMPING = 1.5             # the filter's width: wide, as the wheel swings at 1.2-1.6 Hz
SPEED_BP = [80. / 3.6, 95. / 3.6]


class EquinoxSwayFilter:
  def __init__(self, dt):
    w = math.tan(math.pi * FREQ * dt)
    a0 = 1. + 2. * DAMPING * w + w * w
    self.b0 = (1. + 2. * DAMPING * LEFT * w + w * w) / a0
    self.b1 = 2. * (w * w - 1.) / a0                 # also a1
    self.b2 = (1. - 2. * DAMPING * LEFT * w + w * w) / a0
    self.a2 = (1. - 2. * DAMPING * w + w * w) / a0
    self.state = None

  def reset(self):
    self.state = None

  def update(self, torque, v_ego):
    """Every control step while steering. Runs at any speed, so that it is settled when the car gets faster."""
    torque = float(torque)
    if not math.isfinite(torque):                    # controlsd deals with it, it must not stay in here
      self.reset()
      return torque
    x1, x2, y1, y2 = self.state or (torque,) * 4     # begins as if the command had always been this
    filtered = self.b0 * torque + self.b1 * (x1 - y1) + self.b2 * x2 - self.a2 * y2
    self.state = (torque, x1, filtered, y1)
    return torque + float(np.interp(v_ego, SPEED_BP, [0., 1.])) * (filtered - torque)
