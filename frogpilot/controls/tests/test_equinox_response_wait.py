"""Equinox custom: the accel integrator waits for the car's answer (equinox_pedal_resume.py EquinoxResponseWait)."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.frogpilot.controls.lib import equinox_catch_up as cu
from openpilot.frogpilot.controls.lib.equinox_pedal_resume import MIN_SPEED_MS, EquinoxResponseWait
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

DT = 0.01
KPH = 1 / 3.6
SPEEDS = (20., 39., 60.)


def drive(wait, kph, target, seconds=8., extra=0., delay=0.3, lag=0.2):
  """Closed loop at one speed with the car's gains (gm/interface.py) and its measured pedal response, delay and lag. target(t) is the
  plan, extra a slope the pedal map does not know. (commands, accelerations)"""
  tuning = SimpleNamespace(kpBP=[0.], kpV=[0.], kiBP=[0., 3., 6., 35.], kiV=[0.125, 0.175, 0.225, 0.33], kfDEPRECATED=0.25)
  CP = SimpleNamespace(longitudinalTuning=tuning, enableGasInterceptorDEPRECATED=True, startingState=False, vEgoStarting=0.5)
  toggles = SimpleNamespace(vEgoStarting=0.5, stopAccel=-2., stoppingDecelRate=0.8, human_acceleration=False, startAccel=1.)
  CS = SimpleNamespace(vEgo=kph * KPH, aEgo=extra, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
  lc = LongControl(CP)
  lc.equinox_feedforward = cu.PedalFeedforward()
  if wait:
    lc.equinox_response = EquinoxResponseWait()
  gain = cu.PEDAL_GAIN * float(np.interp(CS.vEgo, cu.RESPONSE_BP, cu.RESPONSE_V))
  sent, commands, accels = [0.] * round(delay / DT), [], []
  for i in range(round(seconds / DT)):
    commands.append(float(lc.update(True, CS, target(i * DT), False, (-3.5, 2.), toggles)))
    sent.append(commands[-1])
    CS.aEgo += (gain * sent.pop(0) + extra - CS.aEgo) * DT / lag
    accels.append(CS.aEgo)
  return commands, accels


def rise(t):
  return float(np.interp(t, [0.5, 1.1], [0., 0.8]))      # 0000004e 305 s


def reached(accels, level):
  return next(i for i, a in enumerate(accels) if a >= level) * DT


@pytest.mark.parametrize("kph", SPEEDS)
def test_a_rising_plan_overshoots_less(kph):
  for delay, lag in ((0.3, 0.2), (0.4, 0.3)):
    before, after = (max(drive(w, kph, rise, delay=delay, lag=lag)[1]) - 0.8 for w in (False, True))
    assert before > 0.08
    assert after < 0.5 * before


@pytest.mark.parametrize("kph", SPEEDS)
def test_the_car_is_not_sluggish(kph):
  before, after = (reached(drive(w, kph, rise)[1], 0.8 * 0.8) for w in (False, True))
  assert after - before < 0.15


@pytest.mark.parametrize("kph", SPEEDS)
def test_a_slope_is_still_filled_in(kph):
  assert drive(True, kph, rise, seconds=15., extra=-0.3)[1][-1] == pytest.approx(0.8, abs=0.03)


def test_a_plan_under_zero_counts_at_once():
  r = EquinoxResponseWait()
  for _ in range(300):
    r.update(0.8, 0.8, 39 * KPH, False, DT)
  assert r.update(-0.3, 0.8, 39 * KPH, False, DT) == pytest.approx(-1.1)


def test_never_more_than_the_plan_asks():
  r = EquinoxResponseWait()
  for i in range(2000):
    a_target, a_ego = np.sin(i * 0.013), np.sin(i * 0.013 - 0.9) + 0.2 * np.sin(i * 0.11)
    error = a_target - a_ego
    assert min(error, 0.) <= r.update(a_target, a_ego, 39 * KPH, i % 400 < 60, DT) <= max(error, 0.)


def test_waits_from_where_the_car_is_after_a_press():
  r = EquinoxResponseWait()
  assert r.update(1., -0.2, 21 * KPH, True, DT) == 0.
  errors = [r.update(1., -0.2, 21 * KPH, False, DT) for _ in range(300)]
  assert errors == sorted(errors) and errors[0] < 0.05
  assert errors[-1] == pytest.approx(1.2, rel=0.01)
  r.reset()
  assert r.update(1., -0.2, 21 * KPH, False, DT) == 0.


def test_nothing_builds_up_while_the_car_stands():
  """00000069 1637 s: the command went 0.20 -> 0.55 in 2 s at a stop, where it does not reach the pedal."""
  before, after = (drive(w, 0., lambda t: 1.2, seconds=2., delay=5.)[0] for w in (False, True))   # delay: the car never moves
  assert before[-1] - before[50] > 0.15
  assert after[-1] - after[100] < 0.01
  assert after[-1] >= 0.25 * 1.2      # the feedforward is still there


def test_the_integrator_still_goes_down_at_a_stop():
  r = EquinoxResponseWait()
  assert r.update(-0.3, 0., 0.5 * KPH, False, DT) == pytest.approx(-0.3)
  assert r.update(0.5, 0.8, 0.5 * KPH, False, DT) == pytest.approx(-0.3)


def test_a_launch_waits_from_where_the_car_is():
  r = EquinoxResponseWait()
  assert r.update(1.2, 0., 0.9 * KPH, False, DT) == 0.
  errors = [r.update(1.2, 0., 3. * KPH, False, DT) for _ in range(300)]
  assert errors == sorted(errors) and errors[0] < 0.05
  assert errors[-1] == pytest.approx(1.2, rel=0.01)     # a car that does not follow is still filled in


def test_a_plan_rising_while_rolling_slowly_waits():
  """00000069 4026 s: the brake let go at 1.1 km/h, the plan rose and the command with it before the car answered."""
  before, after = (drive(w, 4., rise, seconds=1.5, delay=5.)[0][-1] for w in (False, True))
  assert after < before - 0.02


def test_launches_are_unchanged():
  assert EquinoxResponseWait().update(1.2, 0., MIN_SPEED_MS - 0.1, False, DT) == pytest.approx(1.2)
