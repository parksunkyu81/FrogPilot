"""Equinox custom: no integrator windup while the comma pedal comes back after a driver press.

After a brake or gas press the pedal starts again from zero: it is held for 0.2-0.3 s and then rises at a
limited rate (equinox_gm_tune equinox_pedal_limit). The accel PID does not see that limit, so it kept adding
up the missing acceleration, and the pedal then went past what the plan asked for. 2026-12-17 and 12-21
drives, presses released at 10-40 km/h with a target over 0.4 m/s^2: the car peaked more than 0.5 m/s^2
over the target in 32% of them (44 cases).

While the pedal is still coming back, the integrator may go down but not up. The window ends as soon as the
pedal has caught up with the request, when the request leaves it at zero, or after MAX_S. The request handed in
leaves out the slope feedforward: downhill the pedal can settle under it, so a pedal that stopped rising counts
as caught up too.
Everything after that, and every start under MIN_SPEED_MS (launches), is unchanged.

EquinoxCeilingRelease does the same after engine braking (equinox_engine_brake.py) lets go of the pedal, which then
rises at the same limited rate. 2026-12-24 evening: with the integrator held only under the ceiling, each release added
to the request, 0.9 -> 2.0 m/s^2 over ten of them, and the car jumped to 2 m/s^2 on a 0.7 plan.

EquinoxResponseWait covers what is left once the pedal is there: the car itself answers late. The feedforward (equinox_catch_up.py)
hands over the pedal the plan needs at once, but the integrator added the same acceleration again until the car moved.
00000050 919 s: command 0.28 -> 0.41 in 0.8 s while the car had not answered yet, then 1.8 m/s^2 at 921 s. 0000004e 296 and
306 s: the command also peaked at 0.41, the car at 1.6 and 1.2 m/s^2. The integrator now compares the car with the plan as
the car can follow it, RESPONSE_TAU_S behind. What the car still misses after that is filled in as before. A plan under
zero counts at once, so easing off is not later.

Launches wait as well. Under PEDAL_MIN_SPEED_MS the command is not sent to the pedal at all (the standstill launch pedal has its own
level), so the integrator may only go down there. 00000069 1637-1639 s: command 0.20 -> 0.55 with the car standing, all of it on the
pedal as soon as the car rolled, then 2.7 m/s^2; 295 and 3946 s the same. From there up to MIN_SPEED_MS it waits for the car as above.

pedal_is_empty is the same at the other end: the car cannot brake, so a plan under its coast is never met and the integrator
kept going down with the pedal long at zero. 00000042 607-615 s: command -0.98 behind a slower lead, then the lead pulled away
at up to 3 m/s for 4 s while the command climbed back (-0.84 -> -0.22) with the pedal still at zero, until the driver pressed
the gas. The integrator now stops going down where a plan of COAST_ACCEL already gives a zero pedal. A plan under that is
still zero pedal through its feedforward, and the pedal comes back as soon as the plan asks for more than coasting.
"""
import numpy as np

# Until 2026-12-31 this was 10 km/h, so a press let go while rolling just under it still wound up. 00000062 1432 s, brake released at
# 8.8 km/h: command 0.15 -> 0.53 in 1.2 s with the pedal still on its way, then 2.6 m/s^2. Replay: command 0.39, 2.1 m/s^2.
# 00000064 558, 1456 and 2724 s no longer jump. Launches start from a stop, far under this.
MIN_SPEED_MS = 8.5 / 3.6
PEDAL_MIN_SPEED_MS = 1. / 3.6   # equinox_gm_tune's EQUINOX_PEDAL_MIN_SPEED
PEDAL_ON = 0.001      # pedal units
CAUGHT_UP = 0.01      # pedal units under the request
RISE_EPS = 1e-4       # pedal units; the slowest limited rise is about 0.002 per 25 Hz step
SETTLED_S = 0.12      # no rise for three 25 Hz steps: caught up
ZERO_S = 0.6          # past the 0.3 s hold and still no pedal: none is being asked for
MAX_S = 3.0
RELEASE_SETTLED_S = 0.2   # as SETTLED_S, plus the time the release takes to reach the pedal
RESPONSE_TAU_S = 0.5      # the car's 0.3 s delay + 0.2 s lag (tuning-log.md 2026-12-16); 0.6-0.7 s in the drives above
COAST_ACCEL = -0.4        # m/s^2, foot off the pedal: 0.40-0.46 over 25 km/h (tuning-log.md 2026-12-24)


def pedal_is_empty(pedal_for, integral: float, a_target: float, kf: float, v_ego: float) -> bool:
  """True while the integrator has nothing left to take off the pedal. pedal_for: accel command -> pedal, with the slope."""
  return v_ego >= MIN_SPEED_MS and pedal_for(integral + kf * max(a_target, COAST_ACCEL)) <= 0.


class EquinoxPedalResume:
  def __init__(self):
    self.active = False
    self.long_active_last = False
    self.t = 0.
    self.flat_t = 0.
    self.pedal_last = 0.

  def update(self, long_active: bool, v_ego: float, pedal_sent: float, pedal_request: float, dt: float) -> bool:
    """True while the integrator must not wind up. pedal_sent is carOutput.actuatorsOutput.gas, pedal_request
    the pedal the last accel command asks for before the rate limits."""
    if long_active and not self.long_active_last:
      self.active = v_ego >= MIN_SPEED_MS
      self.t = 0.
      self.flat_t = 0.
      self.pedal_last = pedal_sent
    self.long_active_last = long_active

    if not long_active:
      self.active = False
    elif self.active:
      self.t += dt
      self.flat_t = 0. if pedal_sent > self.pedal_last + RISE_EPS else self.flat_t + dt
      self.pedal_last = pedal_sent
      caught_up = pedal_sent > PEDAL_ON and (pedal_sent >= pedal_request - CAUGHT_UP or self.flat_t >= SETTLED_S)
      not_asked = pedal_sent <= PEDAL_ON and self.t >= ZERO_S
      if caught_up or not_asked or self.t >= MAX_S:
        self.active = False
    return self.active


class EquinoxCeilingRelease:
  def __init__(self):
    self.active = False
    self.t = 0.
    self.flat_t = 0.
    self.pedal_last = 0.

  def update(self, long_active: bool, holding: bool, pedal_sent: float, pedal_request: float, dt: float) -> bool:
    """True while the integrator must not wind up: the engine braking ceiling is holding the pedal under the request, or
    let go and the pedal is still on its way back."""
    if not long_active:
      self.active = False
    elif holding:
      self.active = True
      self.t = self.flat_t = 0.
    elif self.active:
      self.t += dt
      self.flat_t = 0. if pedal_sent > self.pedal_last + RISE_EPS else self.flat_t + dt
      if pedal_sent >= pedal_request - CAUGHT_UP or self.flat_t >= RELEASE_SETTLED_S or self.t >= MAX_S:
        self.active = False
    self.pedal_last = pedal_sent
    return self.active


class EquinoxResponseWait:
  def __init__(self):
    self.expected = None   # m/s^2, the plan as the car can have followed it by now

  def reset(self):
    self.expected = None

  def update(self, a_target: float, a_ego: float, v_ego: float, held: bool, dt: float) -> float:
    """The acceleration error for the integrator, never larger than the plan's own and never of the other sign.
    held: the pedal is still on its way (the two classes above), so the car's answer has not started."""
    error = a_target - a_ego
    if v_ego < PEDAL_MIN_SPEED_MS:
      self.expected = min(a_target, a_ego)
      return min(error, 0.)
    if self.expected is None and v_ego < MIN_SPEED_MS:
      self.expected = a_target   # taken over while rolling slowly: only what the plan adds from here on waits
    elif self.expected is None or held:
      self.expected = min(a_target, a_ego)
    else:
      self.expected += (a_target - self.expected) * dt / (RESPONSE_TAU_S + dt)
    if error < 0. and a_target < 0.:
      return error
    return float(np.clip(self.expected - a_ego, min(error, 0.), max(error, 0.)))
