"""Equinox custom: the accel integrator stops going down once the pedal is empty (equinox_pedal_resume.py pedal_is_empty)."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.frogpilot.controls.lib import equinox_catch_up as cu
from openpilot.frogpilot.controls.lib.equinox_pedal_resume import COAST_ACCEL, MIN_SPEED_MS, EquinoxResponseWait, pedal_is_empty
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

DT = 0.01
KPH = 1 / 3.6
KF = cu.BASE_FEEDFORWARD
KI = ([0., 3., 6., 35.], [0.125, 0.175, 0.225, 0.33])   # gm/interface.py
DELAY_S, LAG_S = 0.3, 0.2

# 00000042, 607.3-615.3 s every 0.25 s: speed km/h, acceleration, accel command. No foot on a pedal.
SCENE_V = [30.13, 29.62, 29.15, 28.74, 28.41, 28.09, 27.89, 27.60, 27.22, 26.73, 26.34, 25.88, 25.53, 25.07, 24.78, 24.41, 24.07,
           23.84, 23.49, 23.25, 22.95, 22.55, 22.22, 21.91, 21.63, 21.32, 21.04, 20.85, 20.57, 20.28, 20.10, 19.92, 19.74]
SCENE_A = [-.55, -.56, -.56, -.33, -.40, -.31, -.25, -.27, -.45, -.56, -.46, -.51, -.39, -.44, -.39, -.41, -.49,
           -.37, -.46, -.32, -.35, -.35, -.39, -.36, -.33, -.30, -.39, -.18, -.33, -.39, -.17, -.23, -.19]
SCENE_CMD = [-.81, -.82, -.81, -.81, -.84, -.87, -.91, -.95, -.98, -.98, -.98, -.97, -.96, -.92, -.91, -.88, -.84,
             -.80, -.77, -.73, -.70, -.66, -.62, -.58, -.55, -.51, -.47, -.42, -.38, -.33, -.29, -.26, -.22]
SCENE_DT = 0.25


def pedal_map(accel, v_ego):
  """carcontroller calc_pedal_command on a level road; that module does not load on every PC."""
  if accel < -0.5:
    return 0.
  return float(np.clip(np.interp(v_ego, [0., 3., 6., 20., 30.], [0.058, 0.058, 0.087, 0.156, 0.207]) + accel * cu.PEDAL_GAIN, 0., 1.))


def drive(fixed, v_of, target, seconds, a_of, integral=0.):
  """The real LongControl. a_of(t) is the car with an empty pedal, target(t) the plan, integral where the integrator starts.
  (commands, pedals, integrators, accelerations)"""
  tuning = SimpleNamespace(kpBP=[0.], kpV=[0.], kiBP=KI[0], kiV=KI[1], kfDEPRECATED=KF)
  CP = SimpleNamespace(longitudinalTuning=tuning, enableGasInterceptorDEPRECATED=True, startingState=False, vEgoStarting=0.5)
  toggles = SimpleNamespace(vEgoStarting=0.5, stopAccel=-2., stoppingDecelRate=0.8, human_acceleration=False, startAccel=1.)
  CS = SimpleNamespace(vEgo=v_of(0.), aEgo=a_of(0.), brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
  lc = LongControl(CP)
  lc.equinox_feedforward = cu.PedalFeedforward()
  lc.equinox_response = EquinoxResponseWait()
  lc.pid.i = integral
  sent, from_pedal, out = [0.] * round(DELAY_S / DT), 0., []
  for k in range(round(seconds / DT)):
    t = k * DT
    CS.vEgo = v_of(t)
    empty = fixed and pedal_is_empty(lambda a: pedal_map(a, CS.vEgo), lc.pid.i, target(t), KF, CS.vEgo)
    command = float(lc.update(True, CS, target(t), False, (-4., 2.), toggles, False, empty))
    pedal = pedal_map(command, CS.vEgo)
    sent.append(pedal)
    from_pedal += (sent.pop(0) * float(np.interp(CS.vEgo, cu.RESPONSE_BP, cu.RESPONSE_V)) - from_pedal) * DT / LAG_S
    CS.aEgo = a_of(t) + from_pedal
    out.append((command, pedal, lc.pid.i, CS.aEgo))
  return tuple(np.array(x) for x in zip(*out, strict=True))


def constant(value):
  return lambda t: value


def slow_then_go(t):
  return float(np.interp(t, [5., 5.5], [-1.2, 0.3]))


@pytest.mark.parametrize("kph", [15., 30., 60.])
def test_the_pedal_is_back_soon_after_the_plan_rises(kph):
  def back(fixed):
    pedal = drive(fixed, constant(kph * KPH), slow_then_go, 12., constant(COAST_ACCEL))[1]
    on = np.flatnonzero(pedal[500:] > 0.02)
    return on[0] * DT if len(on) else 99.
  assert back(False) > 2.
  assert back(True) < 0.7


@pytest.mark.parametrize("kph", [15., 30., 60.])
@pytest.mark.parametrize("plan", [-0.5, -0.8, -2.])
def test_a_plan_under_the_coast_still_empties_the_pedal(kph, plan):
  pedal = drive(True, constant(kph * KPH), constant(plan), 10., constant(COAST_ACCEL))[1]
  assert pedal[-300:].max() < 1e-3


@pytest.mark.parametrize("kph", [15., 30., 60.])
def test_downhill_the_pedal_can_still_reach_zero(kph):
  # the car speeds up by itself and the plan is above the level road's coast
  pedal = drive(True, constant(kph * KPH), constant(-0.1), 10., constant(0.1))[1]
  assert pedal[-300:].max() < 5e-3


@pytest.mark.parametrize("kph", [15., 30., 60.])
def test_the_pedal_does_not_jump_or_overshoot(kph):
  _, _, _, accel = drive(True, constant(kph * KPH), slow_then_go, 14., constant(COAST_ACCEL))
  assert accel[500:].max() < 0.3 + 0.2
  assert accel[-1] == pytest.approx(0.3, abs=0.05)


@pytest.mark.parametrize("kph", [20., 40., 60.])
def test_ordinary_driving_is_unchanged(kph):
  def plan(t):
    return 0.3 * np.sin(t * 0.8) + 0.1
  before, after = (drive(f, constant(kph * KPH), plan, 20., constant(COAST_ACCEL))[0] for f in (False, True))
  assert np.abs(before[500:] - after[500:]).max() < 0.05


def test_launches_are_unchanged():
  assert not pedal_is_empty(lambda a: 0., -2., -2., KF, MIN_SPEED_MS - 0.1)


def scene_plan():
  """The plan behind the logged command: command = feedforward x plan + integrator, which adds ki x (plan - acceleration)."""
  i, plan = SCENE_CMD[0] + KF * 0.6, [-0.6]
  for k in range(1, len(SCENE_CMD)):
    v = SCENE_V[k] * KPH
    ki = float(np.interp(v, *KI)) * SCENE_DT
    rest = SCENE_CMD[k] - i + ki * SCENE_A[k]
    a = rest / (KF + ki)
    if a > 0.:
      a = rest / (KF + cu.extra_feedforward(v) + ki)
    i += ki * (a - SCENE_A[k])
    plan.append(a)
  return plan


def test_00000042_615_the_pedal_is_back_before_the_driver_pressed():
  t = np.arange(len(SCENE_V)) * SCENE_DT
  plan = scene_plan()
  assert plan[-8] > 0.1                                  # the plan wanted to speed up while the logged pedal was empty
  assert all(pedal_map(c, v * KPH) == 0. for c, v in zip(SCENE_CMD[:-2], SCENE_V[:-2], strict=True))
  v_of, a_of = (lambda x: float(np.interp(x, t, SCENE_V)) * KPH), (lambda x: float(np.interp(x, t, SCENE_A)))
  wound = SCENE_CMD[0] - KF * plan[0]
  # the new code would not have wound up before the scene either: it starts where the integrator stops at this speed
  stop = next(i for i in np.arange(0., -1., -0.001) if pedal_is_empty(lambda a: pedal_map(a, v_of(0.)), i, -1., KF, v_of(0.)))
  before, after = (drive(f, v_of, lambda x: float(np.interp(x, t, plan)), t[-1], a_of, i) for f, i in ((False, wound), (True, stop)))

  logged = np.interp(np.arange(len(before[0])) * DT, t, SCENE_CMD)
  assert np.abs(before[0] - logged).max() < 0.15, f"the replay is not the drive: {np.abs(before[0] - logged).max():.2f}"

  def first_pedal(run):
    on = np.flatnonzero(run[1] > 0.02)
    return on[0] * DT if len(on) else t[-1]
  earlier = first_pedal(before) - first_pedal(after)
  gain = after[3][-1] - before[3][-1]
  assert earlier > 2., f"pedal {earlier:.2f} s earlier"
  assert gain > 0.2, f"{gain:.2f} m/s^2 more at the press"
