"""Equinox custom: the comma-pedal level (LOW / MID / HIGH / AUTO) and the hidden Acceleration Profile tables."""
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_pedal_level as lvl

DT = 0.05
LOW, MID, HIGH, AUTO = range(4)  # EquinoxPedalLevel values
ECO, STANDARD, SPORT, SPORT_PLUS = 1, 0, 2, 3  # AccelerationProfile values


def step(level, param, kph, highway=False, gas=False, accel=0., long_active=True, brake=False, lead_v_rel=None):
  return level.update(DT, param, kph / 3.6, gas, brake, long_active, long_active, accel,
                      lead_v_rel is not None, lead_v_rel or 0., 0., False, highway=highway)


def run(level, param, kph, seconds, highway=False):
  for _ in range(round(seconds / DT)):
    step(level, param, kph, highway)


@pytest.mark.parametrize("param, want, rise", [
  (LOW, [1.15, 0.98, 0.73, 0.61, 0.50, 0.38, 0.32], 0.90),
  (MID, [1.32, 1.14, 0.85, 0.72, 0.65, 0.50, 0.42], 1.15),
  (HIGH, [1.55, 1.36, 1.30, 1.05, 0.85, 0.69, 0.55], 1.40),
])
def test_levels_are_the_0814_ones(param, want, rise):
  for kph, ceiling in zip((0, 20, 30, 60, 80, 100, 130), want, strict=True):
    level = lvl.EquinoxPedalLevel(log=False)
    assert step(level, param, kph) == pytest.approx(ceiling, abs=0.006)
    assert level.rise_scale == rise


def test_auto_is_high_on_the_motorway_and_mid_elsewhere():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 90, 5)
  assert level.is_auto and level.level == "mid"
  run(level, AUTO, 90, lvl.ZONE_HOLD_S - 1, highway=True)
  assert level.level == "mid"  # not yet held long enough
  run(level, AUTO, 90, 2, highway=True)
  assert level.level == "high"
  run(level, AUTO, 90, 10, highway=True)  # the gain slews there
  assert level.max_accel == pytest.approx(lvl.mid_ceiling(25.) * lvl.level_gain("high", 25.))
  assert level.rise_scale == 1.40
  run(level, AUTO, 90, lvl.ZONE_HOLD_S + 1, highway=False)
  assert level.level == "mid"


def test_auto_needs_the_motorway_flag_and_60_kph():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 59, 30, highway=True)
  assert level.level == "mid"
  run(level, AUTO, 75, 30, highway=False)
  assert level.level == "mid"


def test_a_picked_level_stays_on_the_motorway():
  for param, name in ((LOW, "low"), (MID, "mid"), (HIGH, "high")):
    level = lvl.EquinoxPedalLevel(log=False)
    run(level, param, 100, 30, highway=True)
    assert level.level == name and not level.is_auto


def push(level, kph, seconds, share, **kwargs):
  """openpilot asks for this share of the level's ceiling."""
  for _ in range(round(seconds / DT)):
    step(level, AUTO, kph, accel=share * level.max_accel, **kwargs)


def answer(level, kph, share=1., firm_s=4., gas=False, press_s=1., **kwargs):
  """Cruise, a firm (or not) request, then the driver's press on top of it."""
  run(level, AUTO, kph, 5)
  push(level, kph, firm_s, share, **kwargs)
  for _ in range(round(press_s / DT)):
    step(level, AUTO, kph, gas=gas, brake=not gas, long_active=gas)
  run(level, AUTO, kph, lvl.BRAKE_AGAIN_S + 1)  # a tap votes once no other brake press followed


def votes(level):
  return level.auto.counts["more"], level.auto.counts["less"]


@pytest.mark.parametrize("gas, want", [(True, "high"), (False, "low")])
def test_auto_steps_on_two_presses_of_a_kind(gas, want):
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  answer(level, 45, gas=gas)
  run(level, AUTO, 45, 120)  # cruising between the two does not fade the vote
  assert level.level == "mid"
  answer(level, 45, gas=gas)
  run(level, AUTO, 45, 2)
  assert level.level == want
  assert level.auto.more == level.auto.less == 0.


def tap(level, kph, press_s=1.):
  for _ in range(round(press_s / DT)):
    step(level, AUTO, kph, brake=True, long_active=False)


@pytest.mark.parametrize("again_s, want", [(1., 0), (lvl.BRAKE_AGAIN_S - 1., 0), (lvl.BRAKE_AGAIN_S + 1., 1)])
def test_a_tap_followed_by_more_braking_is_no_vote(again_s, want):
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  push(level, 45, 4., 1.)
  tap(level, 45)
  assert votes(level) == (0, 0)  # not yet
  run(level, AUTO, 45, again_s)
  tap(level, 45, press_s=lvl.BRAKE_TAP_MAX_S + 1.)
  run(level, AUTO, 45, 2 * lvl.BRAKE_AGAIN_S)
  assert votes(level) == (0, want)
  assert level.auto.counts["brake_again"] == 1 - want


def test_slowing_down_in_two_touches_keeps_the_level():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  for _ in range(4):
    push(level, 45, 4., 1.)
    tap(level, 45)
    run(level, AUTO, 45, 3)
    tap(level, 45, press_s=3.)
    run(level, AUTO, 45, 60)
  assert level.level == "mid" and votes(level) == (0, 0)


def test_gas_after_a_tap_keeps_both_votes():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  push(level, 45, 4., 1.)
  tap(level, 45)
  push(level, 45, 4., 1.)
  step(level, AUTO, 45, gas=True)
  run(level, AUTO, 45, lvl.BRAKE_AGAIN_S)
  assert votes(level) == (1, 1)


def test_a_waiting_tap_is_dropped_when_the_road_type_changes():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 90, 60)
  run(level, AUTO, 90, lvl.ZONE_HOLD_S - 2, highway=True)
  push(level, 90, 1., 1., highway=True)
  city = level.auto
  for _ in range(round(0.5 / DT)):
    step(level, AUTO, 90, highway=True, brake=True, long_active=False)
  run(level, AUTO, 90, 5, highway=True)
  assert level.zone == "highway"
  run(level, AUTO, 90, 60)
  assert level.auto is city and votes(level) == (0, 0)


def test_only_a_press_at_a_firm_request_votes():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  for gas in (True, False):
    answer(level, 45, share=lvl.FIRM_SHARE - 0.1, gas=gas)      # far from the ceiling
    answer(level, 45, firm_s=lvl.FIRM_MIN_S - 0.2, gas=gas)     # only just asked for
    answer(level, 45, gas=gas, lead_v_rel=-1.)                  # closing on the lead
  assert votes(level) == (0, 0)
  answer(level, 45, press_s=lvl.BRAKE_TAP_MAX_S + 0.5)          # a brake press that is no tap
  assert votes(level) == (0, 0)


def test_auto_votes_at_the_low_motorway_ceilings():
  # MID asks for no more than 0.50 m/s^2 at 100 km/h, HIGH 0.69: the threshold goes with the ceiling
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 100, 60)
  answer(level, 100, gas=True)
  assert votes(level) == (1, 0)


def test_votes_fade_with_firm_requests():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  answer(level, 45, gas=True)
  push(level, 45, lvl.HALF_LIFE_S, 1.)  # content with a lot of it since
  assert level.auto.more == pytest.approx(0.5, abs=0.02)
  answer(level, 45, gas=True)
  run(level, AUTO, 45, 2)
  assert level.level == "mid"


def test_one_of_each_changes_nothing():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 45, 60)
  for i in range(6):
    answer(level, 45, gas=i % 2 == 0)
  assert level.level == "mid"


def test_crawling_queue_takes_gas_but_no_brake_votes():
  level = lvl.EquinoxPedalLevel(log=False)
  run(level, AUTO, 8, 60)  # mean speed far under QUEUE_ENTER_KPH
  assert level.queue_detector.jam
  answer(level, 22, firm_s=1.)
  assert votes(level) == (0, 0) and level.auto.counts["queue_skipped"] == 1
  answer(level, 22, firm_s=1., gas=True)
  assert votes(level) == (1, 0)


def test_stop_and_go_town_traffic_still_votes():
  level = lvl.EquinoxPedalLevel(log=False)
  for _ in range(4):  # mean speed 22 km/h: a "jam" for the 0.8.14 rules
    run(level, AUTO, 0, 15)
    run(level, AUTO, 44, 15)
  answer(level, 45)
  assert votes(level) == (0, 1)


def test_jam_limits():
  detector = lvl.JamDetector()
  assert (detector.enter_kph, detector.leave_kph) == (25., 30.)


def test_hidden_profiles_keep_their_tables():
  for profile in (ECO, STANDARD, SPORT, SPORT_PLUS):
    for v, want in zip(lvl.SPEED_BP, lvl.PROFILE_CEILINGS[lvl.profile_level(profile)], strict=True):
      assert lvl.EquinoxPedalLevel(log=False).update_profile(DT, profile, v, True) == pytest.approx(want)


TestEquinoxPedalLevel = pytest.collect(globals())
