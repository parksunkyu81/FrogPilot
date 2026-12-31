"""Equinox custom: less acceleration on a free road while a brake is likely (docs/equinox/soft_return_design.md)."""
import math
from types import SimpleNamespace

from openpilot.frogpilot.controls.lib import equinox_free_accel as fa
from openpilot.frogpilot.controls.lib.equinox_engine_brake import INPUTS

DT = 0.05
V = 60. / 3.6
USUAL = 1.0       # the ceiling of the pedal level
X = [0.] * len(INPUTS)


class Chance:
  """Stands in for the model: the chance is what the test says."""
  def __init__(self, p=0.):
    self.p, self.x = p, None

  def predict(self, x):
    self.x = x
    return self.p


class Drive:
  def __init__(self, p=0.):
    self.m = fa.EquinoxFreeAccel(Chance(p))
    self.now = 100.

  def run(self, seconds, p=None, v=V, brake=False, gas=False, active=None, lead=0., usual=USUAL, inputs=X, plan=.7):
    if p is not None:
      self.m.model.p = p
    seen = []
    for _ in range(round(seconds / DT)):
      self.now += DT
      on = not (brake or gas) if active is None else active
      seen.append(self.m.update(self.now, DT, on, v, brake, gas, lead, inputs, plan, usual))
    return seen


def test_a_likely_brake_takes_the_acceleration_away_gradually():
  seen = Drive(.9).run(4.)
  first = next(i for i, c in enumerate(seen) if c < USUAL)
  assert seen[first] >= .7 - fa.FALL * DT - 1e-9        # from the plan of that moment
  down = seen[first:]
  assert max(a - b for a, b in zip(down, down[1:])) <= fa.FALL * DT + 1e-9 and down[-1] == 0.


def test_an_unlikely_brake_changes_nothing():
  assert set(Drive(.25).run(10.)) == {USUAL}


def test_in_between_the_car_still_speeds_up_but_less():
  half = Drive(fa.P_START + fa.P_WIDTH / 2.).run(6.)[-1]
  assert abs(half - fa.CAP_ACCEL / 2.) < .02


def test_comes_back_step_by_step():
  d = Drive(.9)
  d.run(4.)
  back = d.run(8., p=0.)
  steps = [b - a for a, b in zip(back, back[1:])]
  assert max(steps) <= fa.RISE * DT + 1e-9 and back[-1] == USUAL and not d.m.easing


def test_one_frame_of_a_high_chance_does_not_start_it():
  d = Drive()
  d.run(1.)
  assert set(d.run(DT, p=.9) + d.run(3., p=0.)) == {USUAL}


def test_a_pedal_ends_it_at_once():
  for pedal in ({'gas': True}, {'brake': True}, {'active': False}):
    d = Drive(.9)
    d.run(4.)
    assert d.run(DT, **pedal) == [USUAL] and not d.m.easing


def test_leaves_cars_ahead_and_low_speed_to_the_planner():
  assert set(Drive(.9).run(4., lead=3.9 * V)) == {USUAL}
  assert Drive(.9).run(4., lead=4.1 * V)[-1] == 0.
  assert set(Drive(.9).run(4., v=29. / 3.6)) == {USUAL}


def test_never_raises_the_ceiling_or_goes_under_zero_by_itself():
  for usual in (-.8, 0., .3, 2.):
    for plan in (-1., 0., .7, 3.):
      d = Drive(.9)
      seen = d.run(4., usual=usual, plan=plan) + d.run(15., p=0., usual=usual, plan=plan)
      assert max(seen) <= usual and min(seen) >= min(usual, 0.)


def test_missing_or_broken_inputs_do_nothing():
  assert set(Drive(.9).run(4., inputs=None)) == {USUAL}
  assert set(Drive(.9).run(4., inputs=[math.nan] + X[1:])) == {USUAL}


def test_remembers_the_drivers_pedals_with_openpilot_off_too():
  d = Drive()
  d.run(DT)
  assert d.m.model.x[-4:-1] == [math.exp(-12.), math.exp(-3.), math.exp(-12.)]
  d.run(5., brake=True, active=False)
  d.run(5.)
  brake_5s, brake_20s, gas_5s, share = d.m.model.x[-4:]
  assert abs(brake_5s - math.exp(-1.)) < 1e-3 and abs(brake_20s - math.exp(-.25)) < 1e-3
  assert gas_5s < 1e-4 and .06 < share < .08


def test_learners_skip_the_gas_only_when_it_held_the_plan_down():
  d = Drive(.9)
  d.run(4.)
  assert d.m.eased_recently(d.now + 3.9) and not d.m.eased_recently(d.now + 4.1)
  slow = Drive(.9)
  slow.run(4., plan=-.5)
  assert not slow.m.eased_recently(slow.now)


def test_the_weights_of_the_car():
  m = fa.FreeBrakeModel()
  mean = list(m.mean)
  just_braked = mean[:-4] + [1., 1., 0., mean[-1]]
  long_ago = mean[:-4] + [0., 0., 0., mean[-1]]
  assert 0. < m.predict(long_ago) < m.predict(just_braked) < 1.


def test_planner_lowers_only_the_acceleration_ceiling():
  from openpilot.frogpilot.controls.frogpilot_planner import FrogPilotPlanner

  class SM(dict):
    def __init__(self, stale=()):
      super().__init__(carState=SimpleNamespace(brakePressed=False, gasPressed=False), longitudinalPlan=SimpleNamespace(aTarget=.5),
                       radarState=SimpleNamespace(leadOne=SimpleNamespace(status=False, dRel=30.)))
      self.alive = {s: s not in stale for s in ("carState", "carControl", "radarState")}
      self.valid = dict(self.alive)

  def drive(stale=(), engine_brake=True):
    planner = SimpleNamespace(equinox_free_accel=fa.EquinoxFreeAccel(Chance(.9)), equinox_soft_return=None,
                              equinox_engine_brake=SimpleNamespace(inputs=X, eased_recently=lambda now: False) if engine_brake else None,
                              frogpilot_acceleration=SimpleNamespace())
    for _ in range(60):
      planner.frogpilot_acceleration.max_accel = USUAL      # set anew on every frame, as FrogPilotAcceleration does
      FrogPilotPlanner.update_equinox_free_accel(planner, True, V, SM(stale))
    return planner

  held = drive()
  assert held.frogpilot_acceleration.max_accel == 0. and FrogPilotPlanner.equinox_pedal_eased.fget(held)
  assert drive(stale=("radarState",)).frogpilot_acceleration.max_accel == USUAL
  assert drive(engine_brake=False).frogpilot_acceleration.max_accel == USUAL
