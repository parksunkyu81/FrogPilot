"""The speed bump slowdown: 30 km/h at the bump by lifting the pedal alone, and no earlier than that takes."""
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib.equinox_speed_bump import COAST_DECEL, SPEED_BUMP_CAM_TYPE, SpeedBumpPlanner, coast_distance, coast_start_kph

DT = 0.05
KPH = 1. / 3.6


def decel(v_kph):
  return next(d for upper, d in COAST_DECEL if v_kph <= upper)


def approach(planner, set_kph, bumps=(300.,), coast=1., seen_from=295., after=60., foot=None):
  """Nobody touches a pedal: the car holds its speed or coasts. The phone reports the next bump once a second.
  [(metres gone, speed, cap)] and {bump: speed over it}."""
  x, v, a, t, told, told_t = 0., set_kph * KPH, 0., 0., None, -9.
  rows, over = [], {}
  while x < bumps[-1] + after and t < 200.:
    if t - told_t >= 1.:
      ahead = next((b - x for b in bumps if b > x), None)
      told, told_t = int(ahead) if ahead is not None and 1. <= ahead <= seen_from else None, t
    cap = planner.update(SPEED_BUMP_CAM_TYPE if told else 0, told, v, t)
    want = min(set_kph, cap if cap is not None else set_kph) * KPH
    if foot is not None and foot[0] < x < foot[1]:                       # the driver's gas
      want = foot[2] * KPH
    a += (max(min(want - v, .8), -coast * decel(v / KPH)) - a) * DT / .5
    v, t = max(v + a * DT, .5), t + DT
    for b in bumps:
      if x < b <= x + v * DT:
        over[b] = v / KPH
    x += v * DT
    rows.append((x, v / KPH, cap))
  return rows, over


@pytest.mark.parametrize("set_kph, earliest, latest", [(40., 80., 50.), (50., 155., 125.), (60., 245., 215.)])
def test_30_at_the_bump_and_not_too_early(set_kph, earliest, latest):
  rows, over = approach(SpeedBumpPlanner(), set_kph)
  start = next(300. - x for x, _, cap in rows if cap is not None and cap < set_kph - .3)
  assert latest <= start <= earliest
  assert over[300.] == pytest.approx(30., abs=1.5)
  assert min(v for x, v, _ in rows if x < 300.) > 28.5


def test_never_asks_for_less_than_30():
  for set_kph in (20., 35., 60., 80.):
    rows, _ = approach(SpeedBumpPlanner(), set_kph)
    assert min(cap for _, _, cap in rows if cap is not None) == pytest.approx(30.)


def test_slower_than_30_is_left_alone():
  rows, over = approach(SpeedBumpPlanner(), 20.)
  assert over[300.] == pytest.approx(20., abs=.2)


def test_bumps_in_a_row_at_one_speed():
  rows, over = approach(SpeedBumpPlanner(), 50., bumps=(300., 340., 380.))
  assert all(v == pytest.approx(30., abs=1.5) for v in over.values())
  assert all(28.5 < v < 31.5 for x, v, _ in rows if 300. < x < 380.)


def test_released_after_the_last_bump():
  planner = SpeedBumpPlanner()
  rows, _ = approach(planner, 50., after=400.)
  assert planner.phase == 'idle' and rows[-1][2] is None
  after = [(x, v, cap) for x, v, cap in rows if x > 300. + SpeedBumpPlanner.NEXT_WAIT_M + 10.]
  assert after[-1][1] == pytest.approx(50., abs=.5)
  steps = [b - a for (_, _, a), (_, _, b) in zip(after, after[1:]) if a is not None and b is not None]
  assert steps and all(-.01 <= step < 1. for step in steps)            # the cap rises, it does not jump


@pytest.mark.parametrize("gap, top", [(110., 32.), (130., 34.), (160., 36.), (250., 43.), (300., 47.)])
def test_one_steady_speed_between_two_bumps(gap, top):
  rows, over = approach(SpeedBumpPlanner(), 55., bumps=(300., 300. + gap))
  between = [v for x, v, _ in rows if 300. < x < 300. + gap]
  assert max(between) == pytest.approx(top, abs=2.)
  assert sum(v > max(between) - 1.5 for v in between) * DT > 6.          # it stays there, and does not turn round at once
  assert over[300. + gap] == pytest.approx(30., abs=1.5)


def test_the_drivers_gas_raises_the_speed_between_bumps():
  rows, _ = approach(SpeedBumpPlanner(), 70., bumps=(300., 600.), foot=(330., 420., 56.))
  at = {int(x): v for x, v, _ in rows}
  assert at[420] > 52. and at[440] > at[420] - 2.5


def test_a_lone_bump_has_no_speed_of_its_own():
  planner = SpeedBumpPlanner()
  rows, _ = approach(planner, 70., bumps=(300., 1200.))
  assert max(v for x, v, _ in rows if 300. < x < 1200.) == pytest.approx(70., abs=.5)


def test_coasting_back_and_forth():
  for kph in (30., 38., 52., 75.):
    assert coast_start_kph(30., coast_distance(kph, 30.)) == pytest.approx(kph)


def test_the_curve_is_the_measured_coasting():
  assert coast_start_kph(30., 0., COAST_DECEL) == pytest.approx(30.)
  need = ((40. * KPH) ** 2 - (30. * KPH) ** 2) / (2. * .55) + ((60. * KPH) ** 2 - (40. * KPH) ** 2) / (2. * .47)
  assert coast_start_kph(30., need, COAST_DECEL) == pytest.approx(60.)


TestEquinoxSpeedBump = pytest.collect(globals())
