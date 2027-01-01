import time

import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.frogpilot.controls.lib import equinox_turn_help as th
from openpilot.frogpilot.controls.lib.equinox_desire import turn_start_m

V = 21. / 3.6
AWAY = 0.03       # 1/m, about 1 m/s^2 at V


def run(limit, seconds, side, turn_dir, far=False, cancelled=False, curvature=AWAY, v=V, latched=None):
  out = []
  for _ in range(round(seconds / DT_CTRL)):
    out.append(limit.update(-side * curvature, v, turn_dir, far, cancelled, turn_dir != 0. if latched is None else latched) * -side * v ** 2)   # lat accel away from the turn
  return out


@pytest.mark.parametrize("side", [1., -1.])
def test_may_straighten_before_the_turn_but_not_at_it(side):
  limit = th.EquinoxTurnOppositeLimit()
  assert max(run(limit, 1., side, side, far=True)) == pytest.approx(th.TURN_FAR_LAT_ACCEL)
  assert run(limit, 0.5, side, side, far=True, curvature=0.005)[-1] == pytest.approx(0.005 * V ** 2)   # small ones untouched
  assert max(run(limit, 1., side, side, far=False)) == 0.


@pytest.mark.parametrize("side", [1., -1.])
@pytest.mark.parametrize("far", [True, False])
def test_cancel_releases_gradually(side, far):
  limit = th.EquinoxTurnOppositeLimit()
  start = run(limit, 1., side, side, far=far)[-1]
  out = run(limit, 1., side, 0., cancelled=True)
  assert max(b - a for a, b in zip([start] + out, out, strict=False)) <= th.TURN_RELEASE_LAT_JERK * DT_CTRL + 1e-6
  assert out[-1] == pytest.approx(start + th.TURN_RELEASE_LAT_JERK, abs=0.01)
  assert run(limit, th.TURN_RELEASE_S, side, 0., cancelled=True)[-1] == pytest.approx(AWAY * V ** 2)


@pytest.mark.parametrize("side", [1., -1.])
def test_everything_else_is_untouched(side):
  limit = th.EquinoxTurnOppositeLimit()
  for turn_dir, far, cancelled in ((side, True, False), (side, False, False), (0., False, True)):
    assert limit.update(side * AWAY, V, turn_dir, far, cancelled, turn_dir != 0.) == side * AWAY      # toward the turn
  limit.reset()
  assert limit.update(-side * AWAY, V, 0., False, True, False) == -side * AWAY               # an old cancel without a turn
  limit.update(-side * AWAY, V, side, False, False, True)
  assert limit.update(-side * AWAY, V, 0., False, False, False) == -side * AWAY              # done: the bend after the turn is free


def test_far_only_with_a_navigation_turn_ahead():
  start = turn_start_m(V, right=True)
  assert th.turn_is_far("atc right", start + 1., start, 1.) and th.turn_is_far("turn left", 60., turn_start_m(V), -1.)
  assert not th.turn_is_far("turn right", start - 1., start, 1.)
  assert not th.turn_is_far("none", 60., start, 1.) and not th.turn_is_far("fork right", 60., start, 1.)
  assert not th.turn_is_far("atc left", 149., start, 1.) and not th.turn_is_far("turn right prepare", 149., start, -1.)   # the next turn


@pytest.mark.parametrize("side", [1., -1.])
def test_a_turn_the_memory_started_may_follow_the_lane_until_its_place(side):
  """0000005e 1314 s: 29 m before the place, the point 56 m ahead and the lane bending the other way."""
  v = 36. / 3.6
  atc, start = "turn right" if side > 0 else "turn left", turn_start_m(v, right=side > 0)
  far = lambda known: th.turn_is_far(atc, 56., start, side, known)
  assert far(29.) and far(None) and not far(th.TURN_KNOWN_NEAR_M) and not far(-3.)
  assert not th.turn_is_far(atc, start - 1., start, side, 29.)          # near by the navigation's distance: near
  limit = th.EquinoxTurnOppositeLimit()
  assert max(run(limit, 1., side, side, far=far(29.), v=v)) == pytest.approx(th.TURN_FAR_LAT_ACCEL)
  assert max(run(limit, 1., side, side, far=far(9.), v=v)) == 0.
  assert max(run(limit, 1., side, side, far=far(29.), v=v)) == 0.       # and it stays near


def test_a_turn_without_the_navigation_is_far_until_its_place():
  for side in (1., -1.):
    far = lambda known, side=side: th.turn_is_far("none", 0., 20., side, known, alone=True)
    assert far(29.) and not far(th.TURN_KNOWN_NEAR_M) and not far(-3.) and not far(None)
  assert not th.turn_is_far("none", 0., 20., 0., 29., alone=True)


def test_standstill_is_finite():
  assert abs(th.EquinoxTurnOppositeLimit().update(-AWAY, 0., 1., True, False, True)) <= AWAY


@pytest.mark.parametrize("side", [1., -1.])
def test_near_stays_near_until_the_turn_is_over(side):
  limit = th.EquinoxTurnOppositeLimit()
  run(limit, 0.5, side, side, far=False)
  assert max(run(limit, 0.5, side, side, far=True)) == 0.                 # the next instruction, same side
  assert max(run(limit, 0.1, side, 0., latched=True)) == 0.               # the desire pulsed again
  assert max(run(limit, 0.5, side, side, far=True)) == 0.
  run(limit, 0.05, side, 0., latched=False)                               # over
  assert max(run(limit, 0.5, side, side, far=True)) == pytest.approx(th.TURN_FAR_LAT_ACCEL)


@pytest.mark.parametrize("side", [1., -1.])
def test_a_longer_gap_is_not_a_pulse(side):
  limit = th.EquinoxTurnOppositeLimit()
  run(limit, 0.5, side, side)
  out = run(limit, 1., side, 0., latched=True)
  assert max(out[:int(th.TURN_PULSE_GAP_S * 100) - 1]) == 0. and out[-1] > 0.5


@pytest.mark.parametrize("side", [1., -1.])
def test_controlsd_knows_a_turn_without_the_navigation(side):
  """The whole of controlsd's steering with the lane bending the other way, by equinoxNavi.turnMemoryStart and turnMemoryDist."""
  from cereal import car, custom, log
  from opendbc.car.gm.interface import CarInterface

  from openpilot.common.params import Params
  from openpilot.selfdrive.controls.controlsd import Controls

  CP = CarInterface.get_non_essential_params("CHEVROLET_EQUINOX_CC")
  CarInterface.configure_torque_tune(CP.carFingerprint, CP.lateralTuning)
  params = Params()
  params.put("CarParams", CP.to_bytes())
  params.put("FrogPilotCarParams", custom.FrogPilotCarParams.new_message().to_bytes())
  own, desire = (2, log.Desire.turnRight) if side > 0 else (1, log.Desire.turnLeft)

  def away(start, left, atc_type="none", dist=0.):
    controlsd = Controls()
    data = controlsd.sm.data
    model = log.ModelDataV2.new_message()
    model.action.desiredCurvature = -side * AWAY
    data["modelV2"] = model
    data["frogpilotCarState"] = custom.FrogPilotCarState.new_message(alwaysOnLateralAllowed=True)
    data["frogpilotPlan"] = custom.FrogPilotPlan.new_message(lateralCheck=True)
    data["selfdriveState"] = log.SelfdriveState.new_message(active=True, enabled=True)
    data["carState"] = car.CarState.new_message(vEgo=V, leftBlinker=side < 0, rightBlinker=side > 0)
    data["frogpilotModelV2"] = custom.FrogPilotModelDataV2.new_message(equinoxDesire=getattr(desire, "raw", desire), equinoxTurnLatched=own)
    data["equinoxNavi"] = custom.EquinoxNavi.new_message(turnMemoryStart=start, turnMemoryDist=left, atcType=atc_type, xDistToTurn=dist)
    for _ in range(200):
      controlsd.sm.recv_time["equinoxNavi"] = time.monotonic()
      CC, _ = controlsd.state_control()
    return CC.actuators.curvature * -side * V ** 2

  far = pytest.approx(th.TURN_FAR_LAT_ACCEL, rel=.02)
  assert away(own + 4, 25.) == far                                                  # on the way to the place it may follow the lane
  assert away(own + 4, 5.) == pytest.approx(0., abs=1e-6)                           # at the place it may not
  for start in (0, own + 6, 3 - own + 4):                                           # no corner, only told, the other side's
    assert away(start, 25.) == pytest.approx(0., abs=1e-6)
  kind = "turn right" if side > 0 else "turn left"
  assert away(own, 25., kind, 60.) == far and away(own, 5., kind, 60.) == pytest.approx(0., abs=1e-6)      # with the navigation as before
