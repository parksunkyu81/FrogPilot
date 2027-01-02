from openpilot.frogpilot.common.tests import equinox_cases as pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_turn_help as th
from openpilot.selfdrive.modeld.constants import ModelConstants

T = ModelConstants.T_IDXS
SIDES = pytest.mark.parametrize("side", [1., -1.])


def run(h, seconds, side, push_nm, floor, path_floor, steer_max=1.):
  """push_nm: toward the turn. GM driver torque: + is left."""
  return [h.update(side, -push_nm * side, floor, path_floor, steer_max) for _ in range(round(seconds / DT_CTRL))]


def path(curvature, v=4.):
  """A model path of one curvature at one speed: yaws, yaw rates, speeds."""
  return [curvature * v * t for t in T], [curvature * v] * len(T), [v] * len(T)


@SIDES
def test_path_curvature_of_a_steady_turn(side):
  now, ahead = th.path_curvature(*path(0.09 * side), 4., 0.3)
  assert now == pytest.approx(0.09 * side) and ahead == pytest.approx(0.09 * side)


@SIDES
def test_path_ahead_sees_the_wheel_unwind(side):
  v = 5.
  rates = [side * 0.08 * v * max(1. - t / 1.5, 0.) for t in T]
  yaws = [side * 0.08 * v * (min(t, 1.5) - min(t, 1.5) ** 2 / 3.) for t in T]
  now, ahead = th.path_curvature(yaws, rates, [v] * len(T), v, 0.3)
  assert abs(ahead) < 0.5 * abs(now)
  assert th.held_curvature(side, (now, ahead), 0.08 * side) == pytest.approx(ahead)


def test_no_path_no_help():
  assert th.path_curvature([], [], [], 4., 0.3) == (0., 0.)
  yaws, rates, speeds = path(0.09)
  assert th.path_curvature(yaws, rates[:-1], speeds, 4., 0.3) == (0., 0.)


@SIDES
def test_held_curvature_takes_the_least_and_never_points_away(side):
  assert th.held_curvature(side, (0.09 * side, 0.08 * side), 0.05 * side) == pytest.approx(0.05 * side)   # the car's own
  assert th.held_curvature(side, (0.09 * side, 0.03 * side), 0.05 * side) == pytest.approx(0.03 * side)   # unwinding ahead
  assert th.held_curvature(side, (0.09 * side, -0.02 * side), 0.05 * side) == 0.                          # the road bends back
  assert th.held_curvature(side, (-0.09 * side, -0.09 * side), -0.05 * side) == 0.


@SIDES
def test_push_brings_the_path_in_up_to_the_limit(side):
  h = th.EquinoxPathHelp()
  out = run(h, 1., side, 2.9, 0.1, 0.9)
  assert out[-1] == pytest.approx(0.1 + th.PATH_HELP_MAX)
  assert max(b - a for a, b in zip([0.1] + out, out, strict=False)) <= th.PATH_HELP_RISE * DT_CTRL + 1e-9
  h = th.EquinoxPathHelp()
  assert run(h, 1., side, 2.9, 0.1, 0.2)[-1] == pytest.approx(0.2)                                        # a small path adds little


@SIDES
def test_a_light_hand_gets_the_plan_only(side):
  h = th.EquinoxPathHelp()
  assert run(h, 1., side, 0.5, 0.1, 0.9)[-1] == pytest.approx(0.1)
  assert run(h, 3., side, 1.0, 0.1, 0.9)[-1] == pytest.approx(0.1 + 0.5 * th.PATH_HELP_MAX, abs=0.01)
  assert run(h, 1., side, -2., 0.1, 0.9)[-1] == pytest.approx(0.1)                                        # pushing out of the turn


@SIDES
def test_letting_go_ends_it_at_once(side):
  h = th.EquinoxPathHelp()
  run(h, 1., side, 2., 0.1, 0.9)
  out = run(h, th.DRIVER_HELP_OFF_S, side, 0., 0.1, 0.9)                                                  # as long as the latch still holds
  assert out[-1] == pytest.approx(0.1, abs=0.01)
  h.update(0., 0., 0., 0.)
  assert h.extra == 0.


@SIDES
def test_the_plan_is_never_lowered_and_the_limit_never_passed(side):
  h = th.EquinoxPathHelp()
  assert run(h, 1., side, 2., 0.6, 0.2)[-1] == pytest.approx(0.6)
  assert max(run(h, 1., side, 2., 0.9, 1.)) <= 1.
  h = th.EquinoxPathHelp()
  run(h, 1., side, 2., 0.6, 0.9)
  assert max(run(h, 0.1, side, 2., 0.95, 1.)) <= 1.                                                       # the plan jumps up under the extra


@SIDES
def test_command_with_the_help(side):
  # 00000052--1021 s: the plan's floor 0.1 and a command of 0.05 while the driver held the turn with 2.9 Nm
  h = th.EquinoxPathHelp()
  floor = run(h, 1., side, 2.9, 0.1, 0.6)[-1]
  assert th.EquinoxTurnHelp.apply(-0.05 * side, side, floor) == pytest.approx(-0.4 * side)
  assert th.EquinoxTurnHelp.apply(-0.8 * side, side, floor) == pytest.approx(-0.8 * side)                 # a stronger command stays


@SIDES
def test_hand_and_help_settle(side):
  """The driver gives what the car leaves over, 0.2 s late: the two must not swing against each other."""
  need, h, hand, late = 2.4, th.EquinoxPathHelp(), [2.4] * 20, []
  for _ in range(600):
    cmd = h.update(side, -hand[-20] * side, 0.1, 0.9)
    late.append(cmd)
    hand.append(need - 3. * (late[-20] if len(late) >= 20 else 0.1))
  assert max(late[-200:]) - min(late[-200:]) < 0.02


TestEquinoxPathHelp = pytest.collect(globals())
