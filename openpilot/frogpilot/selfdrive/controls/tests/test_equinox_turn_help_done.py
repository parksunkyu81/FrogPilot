from openpilot.frogpilot.common.tests import equinox_cases as pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_turn_help as th

V = 23. / 3.6


def hold(h, seconds, side, push_nm, turn_dir=0., signal_dir=0., turn_done=False):
  """push_nm: toward the turn. GM driver torque: + is left."""
  out = []
  for _ in range(round(seconds / DT_CTRL)):
    out.append(h.update(V, -push_nm * side, turn_dir, signal_dir, turn_done))
  return out


def in_turn(side):
  h = th.EquinoxTurnHelp()
  assert hold(h, 1., side, 1.5, turn_dir=side)[-1] == side
  return h


@pytest.mark.parametrize("side", [1., -1.])
@pytest.mark.parametrize("signal", [0., 1.])
def test_resting_hand_lets_go_after_the_turn(side, signal):
  # 0000004c--1030 s: the next right turn was already within 100 m and the blinker still on
  h = in_turn(side)
  assert hold(h, 0.5, side, 0.7, turn_dir=side)[-1] == side                 # in the turn a light hand still counts
  out = hold(h, 0.5, side, 0.7, signal_dir=signal * side, turn_done=True)
  assert out[round(th.DRIVER_HELP_OFF_S / DT_CTRL)] == 0. and out[-1] == 0.
  assert h.apply(side * 1., h.direction) == side * 1.                       # the command away from the old turn is back


@pytest.mark.parametrize("side", [1., -1.])
def test_a_real_push_is_still_not_fought_after_the_turn(side):
  h = in_turn(side)
  assert hold(h, 1., side, 1.2, turn_done=True)[-1] == side
  assert h.apply(side * 1., h.direction) == 0.


@pytest.mark.parametrize("side", [1., -1.])
def test_pulse_and_abort_keep_the_help(side):
  h = in_turn(side)
  assert hold(h, 0.5, side, 0.7)[-1] == side


@pytest.mark.parametrize("side", [1., -1.])
def test_an_old_done_does_not_touch_the_next_turn(side):
  h = th.EquinoxTurnHelp()
  hold(h, 0.1, side, 1.5, signal_dir=side, turn_done=True)                  # before the next turn, the last one done
  assert h.signal_only and hold(h, 0.5, side, 0.7, signal_dir=side, turn_done=True)[-1] == side
  assert hold(h, 0.5, side, 0.7, turn_dir=side, turn_done=True)[-1] == side


def test_done_only_for_a_completed_turn():
  assert th.turn_is_done(0, "done")
  assert not th.turn_is_done(2, "") and not th.turn_is_done(2, "done")
  assert not any(th.turn_is_done(0, r) for r in ("", "cancel", "speed", "distance", "blinker off", "inactive", "wrong way"))


TestEquinoxTurnHelpDone = pytest.collect(globals())
