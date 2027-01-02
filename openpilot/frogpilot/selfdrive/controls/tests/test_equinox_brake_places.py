import json
import math

import numpy as np

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_brake_places as bp
from openpilot.frogpilot.selfdrive.controls.lib import equinox_engine_brake as eb

DT = 0.05
WALL = 1.79e9
LA, LO = 37.5, 126.9
V = 45. / 3.6


def places(path=None, lines=None, **kw):
  """File work at once instead of in a thread."""
  return bp.BrakePlaces(path, lambda line: lines.append(json.loads(line)) if lines is not None else None, lambda job, *args: job(*args), **kw)


def drive(b, day, brake_at=None, length=500., v=V, heading=0., aside=0., mode=bp.LOG, gps=True, error=3., each=None, **kw):
  """A straight road: from 0 to length m, braking for 15 m from brake_at on. each(b, s) sees every frame and may return update()'s arguments."""
  s, t, out = 0., 1000. * day, []
  r = math.radians(heading)
  while s < length:
    way = s - v * bp.GPS_DELAY_S                      # the fix is that old
    x, y = way * math.sin(r) + aside * math.cos(r), way * math.cos(r) - aside * math.sin(r)
    la, lo = LA + y / bp.M_PER_DEG, LO + x / (bp.M_PER_DEG * math.cos(math.radians(LA)))
    fix = bp.Gps(t=t, la=la, lo=lo, error=error, ok=True, speed=v, bearing=heading) if gps else None
    a = dict(brake=brake_at is not None and brake_at <= s < brake_at + 15., gas=False, v_ego=v, **kw)
    a.update((each(b, s) if each else None) or {})
    b.update(t, WALL + 86400. * day + t, mode, a.pop("v_ego"), a.pop("brake"), a.pop("gas"), fix, **a)
    out.append((s, b.strength, b.share, b.passes))
    s, t = s + v * DT, t + DT
  return np.array(out)


def learned(path, brakes, **kw):
  for day, at in enumerate(brakes):
    b = places(path)
    drive(b, day, at, **kw)
    b.update(1000. * day + 900., WALL, bp.LOG, 0., False, False, None)
    b.store.append(np.array(b.saved, bp.POINT))
  b = places(path)
  b.start()
  return b


def test_two_brakes_at_a_place_are_a_cue_eight_seconds_before(tmp_path):
  out = drive(learned(str(tmp_path / "p.bin"), [300., 306.]), 9)
  first = out[out[:, 1] > .9][0, 0]
  assert 300. - bp.AHEAD_S * V - 12. < first < 306. - bp.AHEAD_S * V + 15.
  assert out[out[:, 0] < 150.][:, 1].max() == 0. and out[out[:, 0] > 345.][:, 1].max() == 0.
  assert out[100, 3] == 2


def test_one_pass_or_a_place_passed_without_braking_is_none(tmp_path):
  assert drive(learned(str(tmp_path / "a.bin"), [300.]), 9)[:, 1].max() == 0.
  assert drive(learned(str(tmp_path / "b.bin"), [300., None, None]), 9)[:, 1].max() == 0.
  half = drive(learned(str(tmp_path / "c.bin"), [300., None]), 9)[:, 1].max()
  assert 0. < half < .3
  assert drive(learned(str(tmp_path / "d.bin"), [300., 300., 300., None]), 9)[:, 1].max() > .8


def test_other_way_or_other_road_is_another_place(tmp_path):
  b = learned(str(tmp_path / "p.bin"), [300., 300.])
  assert drive(b, 9, aside=25.)[:, 3].max() == 0
  assert drive(learned(str(tmp_path / "q.bin"), [300., 300.], heading=180.), 9, heading=0.)[:, 3].max() == 0
  assert drive(learned(str(tmp_path / "r.bin"), [300., 300.], heading=350.), 9, heading=350.)[:, 1].max() > .9      # over north


def test_only_the_newest_passes_count(tmp_path):
  b = learned(str(tmp_path / "p.bin"), [300.] * 4 + [None] * bp.PASSES_MAX)
  out = drive(b, 20)
  assert out[:, 3].max() == bp.PASSES_MAX and out[:, 1].max() == 0.


def test_this_drive_teaches_only_the_next(tmp_path):
  b = places(str(tmp_path / "p.bin"))
  drive(b, 0, 300.)
  assert drive(b, 1)[:, 3].max() == 0


def test_no_position_no_cue_and_nothing_learned(tmp_path):
  path = str(tmp_path / "p.bin")
  for kw in (dict(gps=False), dict(error=25.), dict(error=0.)):
    assert drive(learned(str(tmp_path / f"{kw}.bin".replace(":", "")), [300., 300.], **kw), 9)[:, 3].max() == 0
  b = learned(path, [300., 300.])
  assert drive(b, 9, gps=False)[:, 1].max() == 0.
  assert drive(b, 9, error=25.)[:, 1].max() == 0.


def test_nothing_is_stored_before_the_clock_is_set():
  b = places()
  for i in range(2000):
    b.update(i * DT, 1e6, bp.LOG, V, i % 400 > 380, False, bp.Gps(t=i * DT, la=LA + i * V * DT / bp.M_PER_DEG, lo=LO, error=3., ok=True, speed=V, bearing=0.))
  assert not b.saved


def test_off_does_nothing(tmp_path):
  b = learned(str(tmp_path / "p.bin"), [300., 300.])
  size = (tmp_path / "p.bin").stat().st_size
  assert drive(b, 9, 300., mode=bp.OFF)[:, 1:].max() == 0. and not b.saved and (tmp_path / "p.bin").stat().st_size == size


def kept(each=None):
  """The points a drive of 700 m without a brake leaves."""
  b, points = places(), []
  b.store.append = points.extend
  drive(b, 0, each=each, length=700.)
  return np.array([tuple(q) for q in points] + b.saved, bp.POINT)


def eased_pass(gas=False, slows=True):
  """The memory eases the pedal from 200 to 300 m and nobody brakes."""
  def each(_, s):
    v = V - (min(max(s - 200., 0.), 100.) / 100. * 7. / 3.6 if slows else 0.)
    return dict(eased=200. <= s < 300., gas=gas and 300. <= s < 310., v_ego=v)
  return kept(each)


def test_a_success_without_the_brake_does_not_talk_it_out_of_the_place():
  def at(points, a, b):
    m = (points["la"] * 1e-7 - LA) * bp.M_PER_DEG
    return int(((m > a) & (m < b)).sum())
  assert at(kept(), 55., 295.) == at(eased_pass(slows=False), 55., 295.) == 24         # nothing to slow for: a pass without a brake
  assert at(eased_pass(gas=True), 55., 295.) >= 22                                     # the driver wanted to go on: the same
  assert at(eased_pass(), 55., 295.) == 0 and at(eased_pass(), 0., 45.) == 5           # the road before the place is left out


def test_a_brake_after_the_easing_counts_as_ever():
  b, points = places(), []
  b.store.append = points.extend
  drive(b, 0, 300., each=lambda _, s: dict(eased=200. <= s < 300., v_ego=V - min(max(s - 200., 0.), 100.) / 100. * 7. / 3.6), length=700.)
  points += [np.array(q, bp.POINT) for q in b.saved]
  brakes = [q["brake"] for q in points if q["brake"] != bp.NO_BRAKE]
  assert len(points) > 40 and len(brakes) >= 14 and max(brakes) > 130


def test_files_survive_a_power_cut_and_do_not_grow_for_ever(tmp_path):
  path = tmp_path / "p.bin"
  b = learned(str(path), [300., 300.])
  n = len(b.store.index[1])
  with open(path, "ab") as f:
    f.write(b"\x01\x02\x03")
  b = places(str(path))
  b.start()
  assert len(b.store.index[1]) == n and path.stat().st_size == n * bp.POINT.itemsize
  with open(path, "ab") as f:
    f.write(np.array([(0, 0, 0, 200, 77, 99)], bp.POINT).tobytes())        # a point no version of this wrote
  b = places(str(path))
  b.start()
  assert len(b.store.index[1]) == n and drive(b, 9)[:, 1].max() > .9

  old, new_ = np.zeros(bp.POINTS_MAX, bp.POINT), np.zeros(bp.POINTS_MAX // 2, bp.POINT)
  old["version"] = new_["version"] = bp.VERSION
  new_["when"] = 5
  np.concatenate([old, new_]).tofile(path)
  s = bp.Store(str(path))
  s.load()
  assert len(s.index[1]) == bp.POINTS_MAX and (s.index[1]["when"] == 5).sum() == len(new_)
  assert path.stat().st_size == bp.POINTS_MAX * bp.POINT.itemsize


def test_the_log_has_one_line_per_cue_and_no_coordinates():
  lines = []
  b = places(lines=lines)
  drive(b, 0, 300., each=lambda _, s: dict(cue=200. < s < 205. or 220. < s < 290., prob=.3), length=600.)
  drive(b, 1, None, each=lambda _, s: dict(cue=200. < s < 260., gas=280. < s < 290.), length=600.)
  drive(b, 2, None, each=lambda _, s: dict(cue=200. < s < 260.), length=600.)
  assert [q["end"] for q in lines] == ["brake", "gas", "none"]
  assert lines[0]["p"] == .3 and 6. < lines[0]["after"] < 9. and not {"la", "lo"} & set(lines[0])


# *** the pin on the HUD ***

def pins(each, length=700., **kw):
  """[pin, s it was shown] in order, on a road of its own."""
  b, out = places(), []

  def frame(b_, s):
    if out and out[-1][0] == b_.hud:
      out[-1][1] += DT
    else:
      out.append([b_.hud, DT])
    return each(s)
  drive(b, 0, each=frame, length=length, **kw)
  return [(k, round(s, 1)) for k, s in out if k != bp.HUD_NONE]


def test_a_saved_brake_shows_its_pin_and_then_the_disc():
  assert pins(lambda s: dict(brake=300. < s < 400.)) == [(bp.HUD_SAVED, bp.HUD_SAVED_S)]
  assert pins(lambda s: dict(brake=300. < s < 303.)) == [(bp.HUD_SAVED, bp.HUD_SAVED_S)]
  assert pins(lambda s: dict(brake=300. < s < 303., gas=s > 306.)) == [(bp.HUD_SAVED, .4)]
  assert len(pins(lambda s: dict(brake=300. < s < 303. or 340. < s < 343.))) == 2


def test_no_pin_for_a_brake_that_is_not_saved():
  assert not pins(lambda s: dict(brake=300. < s < 320.), gps=False)
  assert not pins(lambda s: dict(brake=300. < s < 320.), error=25.)


def test_the_pins_of_a_cue_do_not_flicker_and_the_driver_ends_them():
  short = pins(lambda s: dict(cue=300. < s < 302. or 308. < s < 310.))
  assert len(short) == 1 and short[0][0] == bp.HUD_AHEAD and 1. < short[0][1] < 2.
  assert pins(lambda s: dict(cue=300. < s < 340., eased=310. < s < 311.))[1] == (bp.HUD_EASING, bp.HUD_MIN_S)
  assert [k for k, _ in pins(lambda s: dict(cue=300. < s < 340., eased=310. < s < 325.))] == [bp.HUD_AHEAD, bp.HUD_EASING, bp.HUD_AHEAD]
  ended = pins(lambda s: dict(cue=300. < s < 305., eased=300. < s < 305., gas=s >= 305.))
  assert len(ended) == 1 and ended[0][0] == bp.HUD_EASING and ended[0][1] <= .5
  assert [k for k, _ in pins(lambda s: dict(cue=300. < s < 305., eased=300. < s < 305., brake=s >= 305.))] == [bp.HUD_EASING, bp.HUD_SAVED]


def test_switching_it_off_takes_the_pin_away():
  b = places()
  drive(b, 0, length=300., each=lambda _, s: dict(cue=s > 280.))
  assert b.hud == bp.HUD_AHEAD
  b.update(b.t + DT, WALL, bp.OFF, V, False, False, None)
  assert b.hud == bp.HUD_NONE


# *** the cue in engine braking ***

NO_LEAD = (False, 0., 0., 0.)


def new(p):
  """Engine braking whose driving model always sees the chance p."""
  m = eb.EquinoxEngineBrake(log=False)
  m.model = type("M", (), {"predict": staticmethod(lambda x: p)})
  return m


def step(m, level, v=50. / 3.6, lead=NO_LEAD, a_target=0., n=40, allowed=True, gas=False, brake=False, **place):
  for i in range(n):
    m.update(i * DT, DT, level, allowed, v, 0., gas, brake, 0., a_target, lead, NO_LEAD, (0.,) * 5, [0., 1., 2., 4., 6., 10.], [v] * 6, 0.,
             [.02] * 5, [.004] * 5, [0.] * 5, .12, lambda _: .45, **place)
  return m


def with_place(p, place, use, level=eb.RELAXED, a_target=0.7, **kw):
  return step(new(p), level, a_target=a_target, place=place, use_place=use, **kw)


def test_a_place_counts_only_when_used_and_the_model_sees_some_chance():
  m = with_place(.3, 1., True)
  assert m.active and m.place_cue and m.place_leads and m.strength > .9 and m.depth == eb.DEPTH[eb.RELAXED]
  m = with_place(.3, 1., False)                       # log only: the cue is there, the pedal is not touched
  assert not m.active and m.place_cue and not m.place_leads and m.strength == 0.
  m = with_place(eb.PLACE_PROB - .01, 1., True, a_target=0.)
  assert not m.active and not m.place_cue and not m.place_open
  assert not with_place(.3, 0., True).active


def test_a_place_needs_more_of_a_chance_while_accelerating_on_a_free_road():
  v = 50. / 3.6
  far, near = (True, 4.1 * v, 0., 0.), (True, 3.9 * v, 0., 0.)
  for use in (True, False):                           # the same for the log: the auto switch judges the cue as it would be used
    for lead in (NO_LEAD, far):
      for p, a_target, counts in ((.24, .7, False), (.26, .7, True), (.13, .7, False), (.13, .11, False), (.13, .09, True), (.13, -.5, True)):
        m = with_place(p, 1., use, v=v, lead=lead, a_target=a_target)
        assert m.place_open == m.place_cue == counts and m.active == (counts and use)
    assert with_place(.13, 1., use, v=v, lead=near).place_cue                                 # behind a lead as before
    assert not with_place(.11, 1., use, v=v, lead=near).place_cue


def test_the_hold_of_a_place_ends_when_the_road_gets_free():
  near = (True, 30., 0., 0.)
  m = with_place(.2, 1., True, level=eb.BALANCED, lead=near)
  assert m.active and m.place_leads
  step(m, eb.BALANCED, n=60, a_target=.7, place=1., use_place=True)                       # the lead is gone, the plan speeds up
  assert not m.active and not m.place_cue
  step(m, eb.BALANCED, n=20, a_target=0., place=1., use_place=True)                       # the plan no longer does
  assert m.active and m.place_leads


def test_a_place_only_holds_the_speed_on_a_free_road():
  near = (True, 30., 0., 0.)
  for level in (eb.BALANCED, eb.ACTIVE):
    m = with_place(.3, 1., True, level=level)
    assert m.active and m.place_leads and m.depth == 0.
    step(m, level, n=1, lead=near, a_target=.7, place=1., use_place=True)
    assert m.active and m.place_leads and m.depth == eb.DEPTH[level]
    step(m, level, n=1, a_target=.7, place=1., use_place=True)                            # the lead is gone
    assert m.active and m.depth == 0.


def test_a_place_keeps_to_the_rules_of_engine_braking():
  assert not with_place(.3, 1., True, v=24. / 3.6).active                                # under 25 km/h
  assert not with_place(.3, 1., True, lead=(True, 30., 1., 0.)).active                   # the lead pulls away
  m = with_place(.3, 1., True, level=eb.OFF)
  assert m.place_cue and not m.active and m.depth == 0.
  assert with_place(.3, 7., True).strength <= 1.
  for kw in (dict(gas=True), dict(brake=True), dict(allowed=False)):
    m = with_place(.3, 1., True)
    step(m, eb.RELAXED, n=1, place=1., use_place=True, **kw)
    assert not m.active and not m.place_cue and not m.place_leads


def test_without_places_engine_braking_is_as_before():
  for p in (.05, .13, .3, .6):
    a, b = step(new(p), eb.BALANCED), with_place(p, 0., True, level=eb.BALANCED, a_target=0.)
    assert a.strength == b.strength and a.active == b.active


# *** for equinox_auto_switch.py ***

def test_a_road_without_a_cue_is_written_down_too(tmp_path):
  lines = []
  b = learned(str(tmp_path / "p.bin"), [None, None])
  b.log, b.gen = lambda line: lines.append(json.loads(line)), 4
  drive(b, 9, 250., ready=True)
  assert all(q["other"] and q["gen"] == 4 and not q["held"] and "undo" not in q for q in lines)
  assert [q["end"] for q in lines] == ["none", "none", "brake", "none"]          # one after the other, 8 s each
  assert lines[2]["after"] <= bp.OUTCOME_S
  lines.clear()
  drive(learned(str(tmp_path / "q.bin"), [None]), 9, 250., ready=True)      # one pass is no road it knows
  assert not lines


def test_no_other_line_during_a_cue(tmp_path):
  lines = []
  b = learned(str(tmp_path / "p.bin"), [300., 300.])
  b.log = lambda line: lines.append(json.loads(line))
  drive(b, 9, 300., each=lambda b, s: {"cue": b.strength > .15, "ready": s > 200.})
  assert lines[0]["end"] == "brake" and not any("other" in q for q in lines)


def test_only_gas_soon_after_the_pedal_was_held_undoes_it(tmp_path):
  for wait, undone in ((2., True), (6., False)):
    lines = []
    b = learned(str(tmp_path / f"{wait}.bin"), [300., 300.])
    b.log = lambda line, lines=lines: lines.append(json.loads(line))
    drive(b, 9, mode=bp.ON, each=lambda b, s, wait=wait: {"cue": 210. < s < 220., "eased": 210. < s < 220., "gas": s > 220. + wait * V})
    assert [(q["end"], q["undo"], q["mode"]) for q in lines] == [("gas", undone, bp.ON)]


TestEquinoxBrakePlaces = pytest.collect(globals())
