"""python test_rerun.py: the wheel of the scenes driven again (rerun.py). No logs needed."""
import math
from types import SimpleNamespace

import numpy as np

import rerun


def logged(v_kph, seconds=4., hz=1.4, size=1.):
  """A log of a wheel swinging by size degrees, with the torque that did it."""
  w = 2 * math.pi * hz
  for i in range(round(seconds / rerun.DT)):
    t = i * rerun.DT
    yield SimpleNamespace(v=v_kph / 3.6, pedal=.2, torque=.3 * math.sin(w * t + .5), foot=0., angle=size * math.sin(w * t), rate=size * w * math.cos(w * t),
                          accel=-size * w * w * math.sin(w * t), lat=1., roll=.01, hand=False)


def run(v_kph, command, old=False, variant=None, **kw):
  """(wheel new - wheel logged) at every step. old: the wheel as it was for every speed before the one for the highway came."""
  car, out = rerun.Car(**(variant or {})), []
  bp = rerun.FAST_BP
  rerun.FAST_BP = [1e3, 2e3] if old else bp
  try:
    for log in logged(v_kph, **kw):
      if car.angle is not None:
        out.append(car.angle - log.angle)
      car.step(log, log.pedal, command(log.torque))
  finally:
    rerun.FAST_BP = bp
  return np.array(out)


def test_the_same_command_stays_with_the_log():
  for v in (20., 50., 77., 100.):
    assert np.abs(run(v, lambda q: q)).max() < .15, v           # only the steps' own error


def test_nothing_changes_up_to_70():
  for v in (10., 30., 60., 70.):
    assert np.array_equal(run(v, lambda q: q + .2), run(v, lambda q: q + .2, old=True)), v
  assert not np.array_equal(run(75., lambda q: q + .2), run(75., lambda q: q + .2, old=True))


def test_comes_in_without_a_jump():
  ends = [run(v, lambda q: q + .2)[150] for v in (69.9, 70.1, 84.9, 85.1)]
  assert abs(ends[0] - ends[1]) < .1 and abs(ends[2] - ends[3]) < .1


def test_more_torque_turns_the_wheel_that_way_and_to_its_place():
  """At rest in a steady bend the wheel ends where the torque holds it, give or take the friction."""
  w, v = rerun.WHEEL_FAST, 100. / 3.6
  hold = w.k0 + w.k2 * v * v
  for side in (1., -1.):
    car = rerun.Car()
    log = SimpleNamespace(v=v, pedal=.2, torque=-w.bias, foot=0., angle=0., rate=0., accel=0., lat=1., roll=0., hand=False)
    for _ in range(400):
      car.step(log, .2, log.torque + side * .5)
    assert (.5 - w.friction) / hold - .2 < side * car.angle < (.5 + w.friction) / hold
    assert abs(car.rate) < .5


def test_friction_holds_a_still_wheel():
  w = rerun.WHEEL_FAST
  for extra, moves in ((.9, False), (1.5, True)):
    car = rerun.Car()
    log = SimpleNamespace(v=100. / 3.6, pedal=.2, torque=-w.bias, foot=0., angle=0., rate=0., accel=0., lat=1., roll=0., hand=False)
    for _ in range(200):
      car.step(log, .2, log.torque + extra * w.friction)
    assert (abs(car.angle) > .2) == moves


def test_the_code_sees_the_angle_and_the_speed_of_this_runs_wheel():
  c = SimpleNamespace(vEgo=25., aEgo=0., vEgoCluster=25.5, steeringAngleDeg=3., steeringRateDeg=4., gasPressed=False)
  log, car = SimpleNamespace(angle=2.5, rate=4.2), rerun.Car()
  assert rerun.state(c, car, log).steeringRateDeg == 4.           # not let go yet
  car.angle, car.rate = 3.5, -1.8
  s = rerun.state(c, car, log)
  assert abs(s.steeringAngleDeg - 4.) < 1e-9 and abs(s.steeringRateDeg + 2.) < 1e-9 and s.gasPressed is False


def test_every_variant_runs_on_the_highway():
  for variant in rerun.VARIANTS.values():
    d = run(100., lambda q: q * .5, variant=variant)
    assert np.isfinite(d).all() and np.abs(d).max() < 20.


if __name__ == "__main__":
  tests = [f for name, f in list(globals().items()) if name.startswith("test_")]
  for f in tests:
    f()
  print(f"{len(tests)} passed")
