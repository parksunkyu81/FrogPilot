from types import SimpleNamespace

from openpilot.frogpilot.common.tests import equinox_cases as pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_desire as ed
from openpilot.frogpilot.selfdrive.controls.lib.equinox_turn_help import EquinoxTurnHelp, signal_turn_dir

LaneChangeState = log.LaneChangeState


# ── blinker and push toward a near navigation turn: lane keeping lets go ──

@pytest.mark.parametrize("atc_type,dist,expected", [
  ("atc right", 90., 1.), ("turn right", 30., 1.), ("atc left", 90., -1.), ("turn left prepare", 80., -1.),
  ("atc right", 101., 0.), ("atc right", 0., 0.), ("fork right", 90., 0.), ("none", 90., 0.), ("", 0., 0.),
])
def test_signal_side(atc_type, dist, expected):
  assert signal_turn_dir(atc_type, dist) == expected


@pytest.mark.parametrize("side", [1., -1.])
def test_command_against_the_push_is_let_off(side):
  h = EquinoxTurnHelp()
  push = -1.5 * side                               # GM: + is left
  assert h.update(8., push, 0., side) == side and h.signal_only
  assert h.apply(side * 1.0, h.direction) == 0.    # steer = -output: + is left
  assert h.apply(-side * 0.4, h.direction) == pytest.approx(-side * 0.4)   # already toward the turn: untouched
  for _ in range(round(0.2 / DT_CTRL)):
    h.update(8., 0., 0., side)
  assert h.direction == 0. and h.apply(side * 1.0, h.direction) == side


def test_no_help_without_signal_or_push_or_the_other_way():
  for torque, signal in ((-1.5, 0.), (-0.5, 1.), (1.5, 1.)):
    assert EquinoxTurnHelp().update(8., torque, 0., signal) == 0.
  assert EquinoxTurnHelp().update(51 / 3.6, -1.5, 0., 1.) == 0.


def test_turn_desire_brings_the_floor_back():
  h = EquinoxTurnHelp()
  h.update(8., -1.5, 0., 1.)
  assert h.update(8., -1.5, 1., 1.) == 1. and not h.signal_only


# ── blinker left on past a fork ──

def line(y):
  return SimpleNamespace(x=[float(i * 5) for i in range(33)], y=[y] * 33)


def model(right_lane=True):
  return SimpleNamespace(laneLines=[line(-5.2), line(-1.7), line(1.7), line(5.2)], laneLineProbs=[.9, .9, .9, .9],
                         roadEdges=[line(-9.), line(9.)], position=line(0.), orientationRate=SimpleNamespace(z=[0.] * 33),
                         meta=SimpleNamespace(desireState=[1.] + [0.] * 7))


def run(dh, seconds, atc_type, dist, left=True, v_kph=50., torque=0.):
  states = []
  for _ in range(round(seconds / DT_MDL)):
    CS = SimpleNamespace(vEgo=v_kph / 3.6, aEgo=0., leftBlinker=left, rightBlinker=False, steeringPressed=abs(torque) >= 1.,
                         steeringTorque=torque, steeringAngleDeg=0., leftBlindspot=False, rightBlindspot=False)
    dh.update(CS, True, 1.0, modeldata=model(), atc_type=atc_type, atc_dist=dist)
    states.append(dh.lane_change_state)
  return LaneChangeState.laneChangeStarting in states


def helper():
  dh = ed.DesireHelper()
  dh.set_toggles(True, True, 40)
  run(dh, 2., "fork left", 100., left=False)
  return dh


@pytest.mark.parametrize("v_kph", [34., 50.])
def test_leftover_fork_blinker_starts_nothing(v_kph):
  dh = helper()
  assert not run(dh, 1.5, "fork left", 18., v_kph=v_kph)
  assert not run(dh, 0.3, "fork left", -1., v_kph=v_kph)              # the 2026-12-23 start
  assert not run(dh, 3., "turn right prepare", 670., v_kph=v_kph)
  assert not dh.auto_start_pending


def test_push_or_fresh_blinker_still_starts():
  dh = helper()
  run(dh, 1.5, "fork left", 18.)
  run(dh, 2., "none", 0.)
  assert run(dh, 0.5, "none", 0., torque=1.5)
  dh = helper()
  run(dh, 1.5, "fork left", 18.)
  run(dh, 2., "none", 0.)
  run(dh, 0.5, "none", 0., left=False)
  assert run(dh, 2., "none", 0.)


def test_tap_before_the_fork_is_unchanged():
  assert run(helper(), 1., "fork left", 100.)


TestEquinoxSignalHelp = pytest.collect(globals())
