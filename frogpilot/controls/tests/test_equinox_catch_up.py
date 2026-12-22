"""Equinox custom: keeping up with a lead that pulls away (equinox_catch_up.py)."""
import re

from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.frogpilot.controls.lib import equinox_catch_up as cu
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

DT = 0.05
KPH = 1 / 3.6


def test_pedal_gain_is_carcontrollers():
  source = (Path(BASEDIR) / "opendbc_repo/opendbc/car/gm/carcontroller.py").read_text(encoding="utf-8")
  assert float(re.search(r"^EQUINOX_PEDAL_GAIN = ([\d.]+)", source, re.M).group(1)) == cu.PEDAL_GAIN


def test_feedforward_gives_the_measured_pedal():
  for v, response in zip(cu.RESPONSE_BP[2:], cu.RESPONSE_V[2:], strict=True):
    assert (cu.BASE_FEEDFORWARD + cu.extra_feedforward(v)) * cu.PEDAL_GAIN * response == pytest.approx(1.)


def test_feedforward_leaves_launches_and_decel_alone():
  ff = cu.PedalFeedforward()
  assert all(ff.update(1.5, kph * KPH, DT) == 0. for kph in range(0, 14))
  ff.reset()
  assert all(ff.update(-1., 60 * KPH, DT) == 0. for _ in range(20))


def test_feedforward_builds_up_and_resets():
  ff = cu.PedalFeedforward()
  values = [ff.update(1., 60 * KPH, DT) for _ in range(60)]
  assert values[0] < 0.25 * values[-1] and values == sorted(values)
  assert values[-1] == pytest.approx(cu.extra_feedforward(60 * KPH), rel=0.01)
  ff.reset()
  assert ff.a_target == 0.


def smoothing(seconds, state=None, active=True, v=15., v_lead=17., over=0.5, lead_change=0.):
  state = state or cu.OpeningLeadSmoothing()
  for _ in range(round(seconds / DT)):
    scale = state.update(DT, active, v, v_lead, over, lead_change)
  return scale, state


def test_smoothing_eases_and_returns():
  scale, state = smoothing(DT)
  assert cu.SMOOTHING_SCALE < scale < 1.
  scale, state = smoothing(1., state)
  assert scale == pytest.approx(cu.SMOOTHING_SCALE)
  scale, state = smoothing(DT, state, v_lead=14.)
  assert cu.SMOOTHING_SCALE < scale < 1.
  assert smoothing(1., state, v_lead=14.)[0] == pytest.approx(1.)


@pytest.mark.parametrize("case", [dict(active=False), dict(v_lead=15.2), dict(over=-0.1), dict(lead_change=-0.5), dict(v=1., v_lead=3.)])
def test_smoothing_stays_as_set(case):
  assert smoothing(1., **case)[0] == 1.


def test_longcontrol_uses_it_only_when_set():
  tuning = SimpleNamespace(kpBP=[0.], kpV=[0.], kiBP=[0.], kiV=[0.2], kfDEPRECATED=0.25)
  CP = SimpleNamespace(longitudinalTuning=tuning, enableGasInterceptorDEPRECATED=True, startingState=False, vEgoStarting=0.5)
  CS = SimpleNamespace(vEgo=60 * KPH, aEgo=1., brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
  toggles = SimpleNamespace(vEgoStarting=0.5, stopAccel=-2., stoppingDecelRate=0.8, human_acceleration=False, startAccel=1.)
  plain, custom = LongControl(CP), LongControl(CP)
  custom.equinox_feedforward = cu.PedalFeedforward()
  for _ in range(300):
    a, b = (lc.update(True, CS, 1., False, (-3.5, 2.), toggles) for lc in (plain, custom))
  assert plain.long_control_state == LongCtrlState.pid
  assert a == pytest.approx(0.25)
  assert b == pytest.approx(0.25 + cu.extra_feedforward(60 * KPH), rel=0.01)
  custom.update(False, CS, 1., False, (-3.5, 2.), toggles)
  assert custom.equinox_feedforward.a_target == 0.
