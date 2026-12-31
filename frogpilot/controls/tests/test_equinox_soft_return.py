"""Equinox custom: no strong pull right after a brake release (docs/equinox/soft_return_design.md)."""
import math
from types import SimpleNamespace

from openpilot.frogpilot.controls.lib import equinox_soft_return as sr

DT = 0.05
V = 60. / 3.6
USUAL = 1.0       # the ceiling of the pedal level


class Drive:
  def __init__(self):
    self.m = sr.EquinoxSoftReturn()
    self.now = 100.
    self.out = USUAL

  def run(self, seconds, slower=0., v=V, brake=False, gas=False, active=None, lead=0., usual=USUAL, model=True, plan=0.):
    """slower: m/s the driving model expects the car to lose in 4 s"""
    seen = []
    for _ in range(round(seconds / DT)):
      self.now += DT
      pedal = brake or gas
      self.out = self.m.update(self.now, DT, not pedal if active is None else active, v, brake, gas, lead,
                               v - slower if model else None, plan, usual)
      seen.append(self.out)
    return seen


def released(slower=1., **kw):
  d = Drive()
  d.run(1., slower=slower, brake=True, **kw)
  return d


def test_holds_the_speed_after_a_release_while_the_model_expects_less():
  d = released()
  assert set(d.run(3., slower=1.)) == {0.}
  assert d.m.state == sr.HOLDING


def test_every_release_holds_for_a_second_without_the_expectation_too():
  for slower in (0., .2, -2.):
    d = released(slower=slower)
    seen = d.run(8., slower=slower)
    assert set(seen[:round(sr.HOLD_MIN_S / DT)]) == {0.}
    assert .1 < seen[round((sr.HOLD_MIN_S + .5) / DT)] < .2 and seen[-1] == USUAL


def test_without_a_brake_nothing_happens():
  assert set(Drive().run(6., slower=2.)) == {USUAL}


def test_comes_back_step_by_step_and_only_once():
  d = released()
  d.run(1., slower=1.)
  back = d.run(6., slower=0.)
  steps = [b - a for a, b in zip(back, back[1:])]
  assert min(steps) >= 0. and max(steps) <= sr.RAMP * DT + 1e-9
  assert back[int(.3 / DT)] == 0. and back[-1] == USUAL and d.m.state == sr.IDLE     # the second is over, the half second is not
  assert set(d.run(6., slower=2.)) == {USUAL}


def test_ends_after_the_longest_hold_with_the_expectation_still_there():
  d = released()
  seen = d.run(12., slower=1.)
  assert seen[int(4.8 / DT)] == 0. and seen[int(5.5 / DT)] > 0. and seen[-1] == USUAL


def test_the_model_may_see_it_up_to_two_seconds_late():
  late = released(slower=0.)
  assert late.run(1.5)[-1] > 0.
  assert late.run(1., slower=1.)[-1] == 0. and late.m.state == sr.HOLDING
  too_late = released(slower=0.)
  too_late.run(2.5)
  seen = too_late.run(3., slower=1.)
  assert seen == sorted(seen) and seen[-1] == USUAL


def test_openpilot_may_take_over_a_little_later():
  d = released()
  d.run(1., active=False)
  assert set(d.run(1.)) == {0.}
  d = released()
  d.run(2.5, active=False)
  assert set(d.run(3.)) == {USUAL}


def test_the_plan_comes_down_gradually():
  d = released(slower=0.)
  d.run(.5, active=False)
  seen = d.run(1., plan=.7)
  first = next(i for i, c in enumerate(seen) if c < USUAL)
  down = seen[first:]
  assert abs(down[0] - .7) < 1e-9 and down[-1] == 0.
  assert max(a - b for a, b in zip(down, down[1:])) <= sr.FALL * DT + 1e-9


def test_a_pedal_ends_it_at_once():
  d = released()
  d.run(1., slower=1.)
  assert d.run(DT, slower=1., gas=True) == [USUAL]
  assert set(d.run(5., slower=1.)) == {USUAL}      # the gas was the driver's answer
  d = released()
  d.run(1., slower=1.)
  assert d.run(DT, slower=1., brake=True) == [USUAL]
  assert d.run(1., slower=1.)[-1] == 0.            # a new release counts again


def test_stays_out_behind_a_close_car_under_25_kph_and_without_the_pedal():
  assert set(released(lead=2. * V).run(3., slower=1., lead=2. * V)) == {USUAL}
  assert released(lead=3. * V).run(3., slower=1., lead=3. * V)[-1] == 0.
  assert set(released(v=20. / 3.6).run(3., slower=1., v=20. / 3.6)) == {USUAL}
  assert set(released().run(3., slower=1., active=False)) == {USUAL}
  d = released()
  d.run(1., slower=1.)
  assert d.run(DT, slower=1., active=False) == [USUAL]


def test_a_car_moving_in_lets_go_gradually():
  d = released()
  d.run(1., slower=1.)
  seen = d.run(1., slower=1., lead=1.5 * V)
  assert 0. < seen[0] <= sr.RAMP * DT + 1e-9 and abs(seen[-1] - sr.RAMP) < .02


def test_never_raises_the_ceiling_or_goes_under_zero_by_itself():
  for usual in (-.8, 0., .3, 2.):
    d = released(usual=usual)
    seen = d.run(4., slower=1., usual=usual) + d.run(8., usual=usual)
    assert max(seen) <= usual and min(seen) >= min(usual, 0.)


def test_missing_or_broken_model_speed_leaves_only_the_second():
  plain = released(slower=0.).run(8.)
  assert released(model=False).run(8., model=False) == plain
  m = sr.EquinoxSoftReturn()
  m.update(1., DT, False, V, True, False, 0., math.nan, 0., USUAL)
  assert [m.update(1., DT, True, V, False, False, 0., math.nan, 0., USUAL) for _ in plain] == plain


def test_learners_skip_the_gas_for_four_seconds_after():
  d = released()
  assert not d.m.eased_recently(d.now)
  d.run(1., slower=1.)
  assert d.m.eased_recently(d.now + 3.9) and not d.m.eased_recently(d.now + 4.1)


class SM(dict):
  def __init__(self, brake, stale=()):
    t = [0., 2., 4., 10.]
    super().__init__(carState=SimpleNamespace(brakePressed=brake, gasPressed=False), longitudinalPlan=SimpleNamespace(aTarget=0.),
                     modelV2=SimpleNamespace(velocity=SimpleNamespace(t=t, x=[V - .3 * q for q in t])),
                     radarState=SimpleNamespace(leadOne=SimpleNamespace(status=False, dRel=30.)))
    self.alive = {s: s not in stale for s in ("carState", "carControl", "radarState")}
    self.valid = dict(self.alive)


def test_planner_lowers_only_the_acceleration_ceiling():
  from openpilot.frogpilot.controls.frogpilot_planner import FrogPilotPlanner

  def drive(stale=()):
    planner = SimpleNamespace(equinox_soft_return=sr.EquinoxSoftReturn(), equinox_engine_brake=None, frogpilot_acceleration=SimpleNamespace())
    for brake in [True] * 20 + [False] * 20:
      planner.frogpilot_acceleration.max_accel = USUAL      # set anew on every frame, as FrogPilotAcceleration does
      FrogPilotPlanner.update_equinox_soft_return(planner, not brake, V, SM(brake, stale))
    return planner

  held = drive()
  assert held.frogpilot_acceleration.max_accel == 0. and FrogPilotPlanner.equinox_pedal_eased.fget(held)
  assert drive(stale=("radarState",)).frogpilot_acceleration.max_accel == USUAL
