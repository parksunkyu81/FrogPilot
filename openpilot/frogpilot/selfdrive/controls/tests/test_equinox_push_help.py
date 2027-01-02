from openpilot.frogpilot.common.tests import equinox_cases as pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.frogpilot.selfdrive.controls.lib import equinox_turn_help as th

SIDES = pytest.mark.parametrize("side", [1., -1.])
V = 15. / 3.6


def run(h, seconds, side, push_nm, wheel=60., v=V, blinker=1, desire=0., rate=0., curvature=0.05, steer_max=1.):
  """Everything toward the turn (side: + right). blinker: 1 on the turn's side, 0 off, -1 the other. GM: + is left."""
  right, left = blinker * side > 0, blinker * side < 0
  return [h.update(v, -push_nm * side, -(wheel + rate * k * DT_CTRL) * side, curvature * side, left, right, desire * side, steer_max)
          for k in range(round(seconds / DT_CTRL))]


@SIDES
def test_blinker_and_push_give_the_full_command_without_navigation(side):
  out = run(th.EquinoxPushHelp(), 2., side, 2.)
  assert out[-1] == (side, pytest.approx(1.))
  floors = [0.] + [f for _, f in out]
  assert max(b - a for a, b in zip(floors, floors[1:], strict=False)) <= th.PUSH_HELP_RISE * DT_CTRL + 1e-9


@SIDES
def test_help_grows_with_the_push(side):
  h = [run(th.EquinoxPushHelp(), 2., side, nm)[-1][1] for nm in (1.01, 1.25, 1.5, 3.)]
  assert h[0] == pytest.approx(0.51, abs=0.01) and h[1] == pytest.approx(0.75, abs=0.01)
  assert h[2] == pytest.approx(1., abs=0.01) and h[3] == pytest.approx(1.)


@SIDES
def test_no_help_without_blinker_or_push_or_on_the_other_side(side):
  assert run(th.EquinoxPushHelp(), 1., side, 2., blinker=0)[-1] == (0., 0.)
  assert run(th.EquinoxPushHelp(), 1., side, 2., blinker=-1)[-1] == (0., 0.)
  assert run(th.EquinoxPushHelp(), 1., side, 0.9)[-1] == (0., 0.)
  assert run(th.EquinoxPushHelp(), 1., side, -2.)[-1] == (0., 0.)
  assert th.EquinoxPushHelp().update(V, -2. * side, -60. * side, 0., True, True, 0.) == (0., 0.)     # hazard lights


@SIDES
def test_a_lane_change_push_is_not_pulled_back_but_gets_no_force(side):
  h = th.EquinoxPushHelp()
  assert run(h, 2., side, 2., wheel=30.)[-1] == (side, 0.)
  assert run(h, 2., side, 2., wheel=50.)[-1][1] == pytest.approx(1.)                                  # it becomes a turn
  assert run(th.EquinoxPushHelp(), 2., side, 2., wheel=5., desire=1.)[-1][1] == pytest.approx(1.)     # a turn desire: a turn
  assert run(th.EquinoxPushHelp(), 2., side, 2., wheel=5., desire=-1.)[-1] == (side, 0.)


@SIDES
def test_the_wheel_may_already_be_far_round(side):
  assert run(th.EquinoxPushHelp(), 2., side, 2., wheel=380., curvature=0.12, v=11. / 3.6)[-1][1] == pytest.approx(1.)


@SIDES
def test_a_resting_hand_ends_a_lane_change_push(side):
  h = th.EquinoxPushHelp()
  run(h, 1., side, 2., wheel=10.)
  out = run(h, 1., side, 0.8, wheel=10.)
  assert out[round(th.PUSH_HELP_LIGHT_S / DT_CTRL) - 2] == (side, 0.)
  assert out[round(th.PUSH_HELP_LIGHT_S / DT_CTRL)] == (0., 0.) and out[-1] == (0., 0.)
  assert run(h, 0.1, side, 2., wheel=10.)[-1] == (side, 0.)                                           # a new push counts again


@SIDES
def test_short_dips_do_not_end_a_lane_change_push(side):
  h = th.EquinoxPushHelp()
  run(h, 1., side, 2., wheel=10.)
  for _ in range(5):
    assert all(d == side for d, _ in run(h, 0.2, side, 0.8, wheel=10.) + run(h, 0.1, side, 1.2, wheel=10.))


@SIDES
def test_a_resting_hand_keeps_the_help_in_a_turn(side):
  h = th.EquinoxPushHelp()
  run(h, 1., side, 2.)
  assert run(h, 2., side, 0.8)[-1] == (side, pytest.approx(0.3, abs=0.01))                            # the hand is filtered (PATH_HELP_HAND_S)


@SIDES
def test_letting_go_ends_it(side):
  h = th.EquinoxPushHelp()
  run(h, 2., side, 2.)
  assert run(h, 0.05, side, 0.2)[-1][0] == side
  assert run(h, 0.1, side, 0.2)[-1] == (0., 0.)


@SIDES
def test_less_push_is_less_help_at_once(side):
  h = th.EquinoxPushHelp()
  run(h, 2., side, 2.)
  assert run(h, 0.5, side, 0.5)[-1][1] == pytest.approx(0., abs=1e-6)


@SIDES
def test_the_lever_clicking_back(side):
  h = th.EquinoxPushHelp()
  run(h, 2., side, 2.)
  assert run(h, 0.3, side, 2., blinker=0)[-1][0] == side
  assert run(h, 0.3, side, 2., blinker=0)[-1] == (0., 0.)
  run(h, 2., side, 2.)
  assert run(h, 0.01, side, 2., blinker=-1)[-1] == (0., 0.)


@SIDES
def test_none_while_the_wheel_comes_back_or_spins_in(side):
  h = th.EquinoxPushHelp()
  run(h, 1., side, 2., wheel=200.)
  assert run(h, 1., side, 2., wheel=200., rate=-60.)[-1][1] == pytest.approx(0., abs=1e-6)
  assert run(th.EquinoxPushHelp(), 1., side, 2., rate=400.)[-1][1] < 0.05
  assert run(th.EquinoxPushHelp(), 1.5, side, 2., rate=120.)[-1][1] == pytest.approx(1.)


@SIDES
def test_speed_and_lateral_accel_limits(side):
  assert run(th.EquinoxPushHelp(), 2., side, 2., v=35. / 3.6, curvature=0.01)[-1][1] == pytest.approx(0.5, abs=0.01)
  assert run(th.EquinoxPushHelp(), 2., side, 2., v=41. / 3.6, curvature=0.01)[-1] == (0., 0.)
  assert run(th.EquinoxPushHelp(), 2., side, 2., v=30. / 3.6, curvature=3. / (30. / 3.6) ** 2)[-1][1] == pytest.approx(0.5, abs=0.01)
  assert run(th.EquinoxPushHelp(), 2., side, 2., v=30. / 3.6, curvature=3.6 / (30. / 3.6) ** 2)[-1][1] == pytest.approx(0.)


def sent_then_push(side, sent, push_nm, desire=1., v=V, curvature=0.03, rate=0., seconds=0.01, h=None):
  """The car steers with the forces in sent (toward the turn) under a light hand, then the driver pushes. The floors of the push."""
  h = h or th.EquinoxPushHelp()
  right, left = side > 0, side < 0
  wheel = 60.
  for force in sent:
    assert h.update(v, 0., -wheel * side, curvature * side, left, right, desire * side, 1., -force * side) == (0., 0.)
    wheel += rate * DT_CTRL
  floors = []
  for _ in range(round(seconds / DT_CTRL)):
    direction, floor = h.update(v, -push_nm * side, -wheel * side, curvature * side, left, right, desire * side, 1., -sent[-1] * side)
    assert direction == side
    floors.append(floor)
    wheel += rate * DT_CTRL
  return floors


@SIDES
def test_a_push_in_a_turn_takes_over_the_force(side):
  # 00000064 at 2655.05 s: the command was going from 0.65 to 0.10 as the driver turned the wheel on at about 150 deg/s
  sent = [0.65] * 10 + [0.65 - 0.02 * k for k in range(20)]
  floors = sent_then_push(side, sent, 1.5, v=14.9 / 3.6, rate=150., seconds=0.5)
  assert floors[0] == pytest.approx(th.PUSH_HELP_START_MAX) and min(floors) >= th.PUSH_HELP_START_MAX - 1e-9
  assert max(b - a for a, b in zip(floors, floors[1:], strict=False)) <= th.PUSH_HELP_RISE * DT_CTRL + 1e-9
  assert sent_then_push(side, sent, 1.0)[0] == pytest.approx(0.5)                                     # no more than the hand asks for


@SIDES
def test_only_the_recent_force_toward_the_turn_is_taken_over(side):
  recent = round(th.PUSH_HELP_RECENT_S / DT_CTRL)
  assert sent_then_push(side, [0.4] * recent, 2.)[0] == pytest.approx(0.4)
  assert sent_then_push(side, [0.6] * 10 + [0.1] * recent, 2.)[0] == pytest.approx(0.1)
  assert sent_then_push(side, [-0.6] * recent, 2.)[0] == 0.                                           # it steered the other way


@SIDES
def test_no_force_is_taken_over_without_the_turn_desire(side):
  assert sent_then_push(side, [0.6] * 30, 2., desire=0.)[0] <= th.PUSH_HELP_RISE * DT_CTRL + 1e-9
  assert sent_then_push(side, [0.6] * 30, 2., desire=-1.)[0] <= th.PUSH_HELP_RISE * DT_CTRL + 1e-9


@SIDES
def test_the_limits_hold_when_the_force_is_taken_over(side):
  sent = [0.6] * 30
  assert sent_then_push(side, sent, 2., v=39. / 3.6, curvature=0.01)[0] == pytest.approx(0.1)
  assert sent_then_push(side, sent, 2., v=30. / 3.6, curvature=3.6 / (30. / 3.6) ** 2)[0] == pytest.approx(0.)
  assert sent_then_push(side, sent, 2., rate=-60.)[0] == pytest.approx(0.)                            # the wheel comes back
  h = th.EquinoxPushHelp()
  sent_then_push(side, sent, 2., seconds=0.5, h=h)
  assert run(h, 0.11, side, 0., desire=1.)[-1] == (0., 0.)                                            # letting go still ends it


@SIDES
def test_never_over_the_steering_limit(side):
  assert run(th.EquinoxPushHelp(), 2., side, 3., steer_max=0.8)[-1][1] == pytest.approx(0.8)


@SIDES
def test_the_command_is_raised_toward_the_turn_and_never_lowered(side):
  # controlsd's steer: + is left
  assert th.EquinoxTurnHelp.apply(0.4 * side, side, 0.7) == pytest.approx(-0.7 * side)     # it pulled against the turn
  assert th.EquinoxTurnHelp.apply(-0.9 * side, side, 0.7) == pytest.approx(-0.9 * side)
  assert th.EquinoxTurnHelp.apply(0.4 * side, 0., 0.) == pytest.approx(0.4 * side)


TestEquinoxPushHelp = pytest.collect(globals())
