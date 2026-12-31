"""Equinox custom: no strong pull right after the driver lets go of the brake (EquinoxSoftReturn).

The owner brakes with nobody close ahead (a light, a junction, slower traffic far off), lets go, the car goes back for the set speed at once
and the owner has to brake again. 00000006c 19:13:53: 1 s after the release the pedal went 0 -> 0.28 at 67 km/h towards 75, then the brake.
The acceleration followed the plan there, so it is the plan and not the pedal map.

After every such release the speed is held for HOLD_MIN_S, and longer while the driving model expects the car to be SLOWER_MS or more slower in 4 s,
seen at the release or up to WATCH_S after it. Until 2027-01-01 only that expectation started it: it stopped 13 of the 67 times the car sped up
and the driver braked again (0000006c 19:12:46: the model expected more speed). With the second for every release it stops more than twice as many.
Holding means:
the ceiling of the planner's acceleration goes from the plan of that moment down to 0 at FALL (seen a second late the plan otherwise
dropped 0.28 m/s^2 in one frame, comma 3 planner). Once HOLD_MIN_S is over and the model has not expected it for OPEN_S, or after HOLD_MAX_S, the ceiling
goes up by RAMP a second until the usual one is reached.

It only takes away acceleration. The ceiling never goes under 0 here, so it does not slow the car, and the car ahead, corners and cameras stay
with the planner. The gas or brake pedal ends it at once. Behind a car nearer than CLOSE_S the planner follows, and this does not start.
In experimental mode the planner does not use this ceiling and nothing changes.

Replay and numbers: tuning-log.md 2026-12-31 and 2027-01-01, docs/equinox/soft_return_design.md.
"""
import math

MIN_SPEED_MS = 25. / 3.6
SLOWER_MS = 1. / 3.6      # the driving model's speed in MODEL_T_S under the car's
MODEL_T_S = 4.
CLOSE_S = 2.5             # time gap of a car ahead that the planner follows by itself
WATCH_S = 2.              # after the release openpilot takes over, or the model sees it, a little later
HOLD_MIN_S = 1.           # after every release
HOLD_MAX_S = 5.
OPEN_S = 0.5
FALL = 1.0                # m/s^2 per second, down to the held speed
RAMP = 0.3                # m/s^2 per second, back up
FILTER_S = 0.25
EASED_S = 4.              # a gas press this long after it answers the held speed, not the pedal level or the gap

IDLE, HOLDING, RETURNING = range(3)   # frogpilotPlan.equinoxSoftReturn


class EquinoxSoftReturn:
  def __init__(self):
    self.state = IDLE
    self.ceiling = 0.       # m/s^2, while not IDLE
    self.since_brake = math.inf
    self.held_s = 0.
    self.open_s = 0.
    self.done = False       # started for this release already
    self.slower = None      # m/s, the model's speed in 4 s less the car's, filtered
    self.last_t = -math.inf

  def eased_recently(self, now):
    return now - self.last_t < EASED_S

  def update(self, now, dt, active, v_ego, brake, gas, lead_distance, model_v, a_target, ceiling):
    """Once per planner frame. active: openpilot has the pedal, with fresh messages. lead_distance: m, 0 without a car ahead.
    model_v: the driving model's speed in MODEL_T_S, None when not known.
    a_target: the plan now. Returns the ceiling to use, never over the one handed in."""
    if model_v is None or not math.isfinite(model_v):
      self.slower = None
    else:
      slower = model_v - v_ego
      self.slower = slower if self.slower is None else self.slower + (slower - self.slower) * dt / (FILTER_S + dt)
    expects_slower = self.slower is not None and self.slower < -SLOWER_MS

    if brake or gas:
      self.state, self.done = IDLE, False
      self.since_brake = 0. if brake else math.inf   # the gas is the driver's answer: nothing to wait for
      return ceiling
    self.since_brake += dt
    if not active:
      self.state = IDLE
      return ceiling

    close = 0. < lead_distance < CLOSE_S * v_ego
    if self.state == IDLE:
      if not (self.since_brake <= WATCH_S and not self.done and not close and v_ego >= MIN_SPEED_MS):
        return ceiling
      self.state, self.held_s, self.open_s, self.done = HOLDING, 0., 0., True
      self.ceiling = max(min(a_target, ceiling), 0.)
    elif self.state == RETURNING and self.since_brake <= WATCH_S and expects_slower and not close:
      self.state = HOLDING          # the model saw it late
    elif self.state == HOLDING:
      self.ceiling = max(self.ceiling - FALL * dt, 0.)
      self.held_s += dt
      self.open_s = 0. if expects_slower else self.open_s + dt
      if close or self.held_s >= HOLD_MAX_S or (self.held_s >= HOLD_MIN_S and self.open_s >= OPEN_S):
        self.state = RETURNING
    if self.state == RETURNING:
      self.ceiling += RAMP * dt
      if self.ceiling >= ceiling:
        self.state = IDLE
        return ceiling
    self.last_t = now
    return min(self.ceiling, ceiling)
