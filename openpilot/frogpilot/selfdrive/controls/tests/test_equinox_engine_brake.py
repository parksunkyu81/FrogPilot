import json
from types import SimpleNamespace

from openpilot.frogpilot.car.tunes import equinox_gm_tune as cc
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_engine_brake as eb
from openpilot.frogpilot.selfdrive.controls.lib import equinox_follow_gap as fg
from openpilot.frogpilot.selfdrive.controls.lib import equinox_pedal_level as lvl

DT = 0.05
T = [0., 1., 2., 4., 6., 10.]
V = 50. / 3.6
NO_LEAD = (False, 0., 0., 0.)
CLOSING = (True, 22., -5., -1.5)


def step(m, level=eb.BALANCED, v=V, lead=NO_LEAD, slowing=0., n=40, **kw):
  # an empty road at a steady speed, with the driving model's numbers as logged there (12-21/22/23)
  a = dict(allowed=True, a_ego=0., gas=False, brake=False, pitch=0., a_target=0., lead_two=NO_LEAD, leads_v3=(0., 0., 0., 0., 0.),
           model_v_t=T, model_v_x=[max(v - slowing * t, 0.) for t in T], model_accel=-slowing, brake_probs=[0.02] * 5, gas_probs=[0.004] * 5,
           hard_brake_probs=[0.] * 5, pedal_cmd=0.12, coast_fn=lambda _: 0.45, held=False)
  a.update(kw)
  for i in range(n):
    m.update(i * DT, DT, level, a["allowed"], v, a["a_ego"], a["gas"], a["brake"], a["pitch"], a["a_target"], lead, a["lead_two"], a["leads_v3"],
             a["model_v_t"], a["model_v_x"], a["model_accel"], a["brake_probs"], a["gas_probs"], a["hard_brake_probs"], a["pedal_cmd"], a["coast_fn"],
             held=a["held"])
  return m


def new():
  return eb.EquinoxEngineBrake(log=False)


def test_free_road_stays_off():
  assert not step(new()).active


def test_closing_lead_turns_it_on_and_off_only_logs():
  for level in (eb.RELAXED, eb.BALANCED, eb.ACTIVE):
    m = step(new(), level, lead=CLOSING)
    assert m.active and m.strength > 0.9 and m.depth == eb.DEPTH[level]
  off = step(new(), eb.OFF, lead=CLOSING)
  assert off.strength > 0.9 and not off.active and off.depth == 0.
  assert not step(new(), 7, lead=CLOSING).active


def test_free_road_needs_a_surer_cue_while_accelerating():
  far, near = (True, 4.1 * V, 0., 0.), (True, 3.9 * V, 0., 0.)

  def active(prob, a_target, lead):
    m = new()
    m.model = SimpleNamespace(predict=lambda x: prob)
    return step(m, eb.RELAXED, lead=lead, a_target=a_target).active
  for lead in (NO_LEAD, far):
    assert not active(0.44, 0.7, lead) and active(0.47, 0.7, lead)
    assert active(0.25, 0., lead)                        # not accelerating: as before
  assert active(0.25, 0.7, near)                         # a lead within 4 s: as before
  assert step(new(), lead=(True, 60., -9., -1.5), a_target=0.7).active      # a far lead closing in fast still counts


def test_free_road_holds_the_speed_and_does_not_slow_the_car():
  far, near = (True, 4.1 * V, 0., 0.), (True, 3.9 * V, 0., 0.)

  def ceiling(a_target, lead, level):
    m = new()
    m.model = SimpleNamespace(predict=lambda x: 0.9)
    step(m, level, lead=lead, a_target=a_target)
    assert m.active and m.strength > 0.9
    return cc.equinox_engine_brake_ceiling(V, 0., m.strength, m.depth)
  hold = cc.equinox_engine_brake_ceiling(V, 0., 1., 0.)
  for level in (eb.RELAXED, eb.BALANCED, eb.ACTIVE):
    for lead in (NO_LEAD, far):
      assert ceiling(0.7, lead, level) == ceiling(0., lead, level) == hold         # 2026-12-30: 36 to 26 km/h towards a green light
  for level in (eb.BALANCED, eb.ACTIVE):
    assert ceiling(0.7, near, level) < 0.75 * hold                                 # behind a lead as before
    assert ceiling(-0.3, NO_LEAD, level) < 0.75 * hold                             # the plan slows for something: as before


def test_weak_cues_do_not_switch_it_on_and_off():
  def starts(level, probs):
    m, n, last = new(), 0, False
    for i, p in enumerate(probs):
      m.model = SimpleNamespace(predict=lambda x, p=p: p)
      step(m, level, n=1)
      on = m.run is not None
      assert m.active == (on and level != eb.OFF)
      n, last = n + (on and not last), on
    return n
  weak, sure = 0.15 + 0.35 * 0.12, 0.15 + 0.35 * 0.3
  for level in (eb.OFF, eb.RELAXED):
    assert starts(level, ([weak] * 30 + [0.] * 30) * 4) == 0           # under the start: never on
    assert starts(level, [sure] * 30 + [weak] * 100) == 1              # once on, a weak cue keeps it on
    assert starts(level, [sure] * 30 + [0.] * 60 + [sure] * 30) == 2


def test_foot_or_takeover_ends_it_at_once():
  for kw in ({"gas": True}, {"brake": True}, {"allowed": False}, {"pitch": None}, {"a_ego": float("nan")}, {"brake_probs": []}, {"leads_v3": None}):
    m = step(new(), lead=CLOSING)
    assert m.active
    step(m, lead=CLOSING, n=1, **kw)
    assert not m.active and m.strength == 0., kw


def test_log_waits_for_the_driver_past_the_next_activation():
  def outcomes(frames):
    m, lines, now = new(), [], 0.
    m._write = lambda runs: lines.extend(json.loads(m._line(run)) for run in runs)
    for strength, gas, brake, n in frames:
      for _ in range(n):
        m.strength = strength
        m._follow(now, eb.OFF, V, gas, brake, NO_LEAD, 0.12)
        now += DT
    return [(x["end"], x["gas_after"], x["brake_after"]) for x in lines]
  on, off, brake, gas = (1., False, False, 20), (0., False, False, 20), (0., False, True, 1), (0., True, False, 1)
  assert outcomes([on, off, on, brake]) == [("brake", None, 2.), ("brake", None, 0.)]
  assert outcomes([on, off, on, gas]) == [("gas", 2., None), ("gas", 0., None)]
  assert outcomes([on, (0., False, False, 130), brake]) == [("none", None, None)]             # 6 s are over before the brake
  assert outcomes([on, off, (1., False, False, 130), brake]) == [("none", None, None), ("brake", None, 0.)]


def test_eased_recently_covers_a_held_pedal_and_four_seconds_after():
  assert not new().eased_recently(0.)
  m = step(new(), lead=CLOSING)
  assert m.active and not m.eased_recently(2.)                         # on, but the pedal was under the ceiling anyway
  m = step(new(), lead=CLOSING, held=True)                             # last frame at 1.95 s
  step(m, lead=CLOSING, n=1, gas=True)
  assert not m.active and m.eased_recently(5.9) and not m.eased_recently(6.)


def test_gas_against_engine_braking_teaches_nothing():
  def votes(eased):
    level = lvl.EquinoxPedalLevel(log=False)
    for i in range(600):                                               # a press only votes near the level's own ceiling
      level.update(DT, 3, V, i >= 590, False, True, True, 0. if eased else level.max_accel, False, 0., 0., False)
    return level.auto.counts["more"]
  assert votes(False) == 1 and votes(True) == 0
  def gap(eased):
    g = fg.GapScaleLearner(log=False)
    for i in range(600):
      g.update(i * DT, DT, V, i >= 590, False, True, 0.1, 0., False, True, 40., 0., pedal_eased=eased)
    return g.gap_scale
  assert gap(False) < 1. and gap(True) == 1.


def test_slow_or_opening_lead_lets_go():
  assert not step(new(), v=20. / 3.6, lead=CLOSING).active
  m = step(new(), lead=CLOSING)
  assert not step(m, lead=(True, 22., 1., 0.), n=60).active


TestEquinoxEngineBrake = pytest.collect(globals())
