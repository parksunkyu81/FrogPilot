import numpy as np

from openpilot.frogpilot.controls.lib.equinox_corner import CORNER_MIN_SPEED, MIN_STEER_SPEED, RIGHT_LAT_ACCEL, STEER_LEFT, STEER_RIGHT, EquinoxCornerWarning, \
  EquinoxCurveExit, EquinoxSteerLimit, corner_geometric_lat_accel, corner_lat_accel, corner_speed, far_curvature_gain

DT = 0.05


def drive(w, seconds, v_kph=25., accel=0., angle=0., lat=True, pressed=False):
  v = v_kph / 3.6
  shown = [w.active] + [w.update(DT, lat, pressed, v, accel, angle) for _ in range(round(seconds / DT))]
  return sum(b and not a for a, b in zip(shown, shown[1:], strict=False))  # notices started


def test_right_corners_only():
  assert corner_lat_accel(1 / 25., 1.9) == RIGHT_LAT_ACCEL
  assert corner_lat_accel(-1 / 25., 1.9) == 1.9
  assert corner_lat_accel(0., 1.9) == 1.9


def test_fast_corners_keep_the_normal_limit():
  assert corner_lat_accel(1 / 400., 1.9) == 1.9
  limits = corner_lat_accel(1 / np.linspace(20., 500., 200), 1.9)
  assert np.all(np.diff(limits) >= 0.)


def test_never_above_the_given_limit():
  assert np.all(corner_lat_accel(1 / np.linspace(5., 500., 200), 1.1) == 1.1)


def test_bank_never_raises_the_right_limit():
  for bank in (0., 0.3, 1.):
    assert np.allclose(corner_geometric_lat_accel(1 / np.linspace(5., 130., 50), 1.9, bank), RIGHT_LAT_ACCEL)
    assert np.isclose(corner_geometric_lat_accel(1 / 400., 1.9, bank), 1.9 + bank)  # fast corners as before
  assert corner_geometric_lat_accel(1 / 25., 1.9, -1.) == 1.9 - 1.
  assert corner_geometric_lat_accel(1 / 25., 1.9, -3.) == 0.


def test_left_and_straight_keep_the_bank():
  for curvature in (-1 / 25., -1 / 400.):
    assert np.isclose(corner_geometric_lat_accel(curvature, 1.9, 0.3), 1.6)
    assert np.isclose(corner_geometric_lat_accel(curvature, 1.9, -0.3), 2.2)
  assert corner_geometric_lat_accel(0., 1.9, 0.3) == 1.9


def test_far_curves_count_tighter():
  assert np.allclose(far_curvature_gain(np.array([0., 1., 1.5, 2., 8.])), [1., 1., 1.05, 1.1, 1.1])


def test_junction_turns_are_as_slow_as_the_steering_needs():
  assert np.isclose(corner_speed(1 / 30., 1.9, 0.), STEER_RIGHT * 30.)
  assert np.isclose(corner_speed(-1 / 25., 1.9, 0.), STEER_LEFT * 25.)
  assert corner_speed(1 / 30., 1.9, 0.) < 6. < np.sqrt(RIGHT_LAT_ACCEL * 30.)      # slower than the lateral accel alone asks for
  assert np.isclose(corner_speed(1 / 30., 1.9, 1.), STEER_RIGHT * 30.)             # the road bank does not help the wheel


def test_wider_corners_are_as_before():
  for curvature, limit in ((1 / 45., RIGHT_LAT_ACCEL), (1 / 100., RIGHT_LAT_ACCEL), (1 / 400., 1.9), (-1 / 35., 1.9), (-1 / 200., 1.9)):
    assert np.isclose(corner_speed(curvature, 1.9, 0.), np.sqrt(limit / abs(curvature)))


def test_never_slowed_into_the_steering_cutoff():
  assert CORNER_MIN_SPEED - MIN_STEER_SPEED > 6. / 3.6                              # the speed fell up to 6 km/h under a low target
  for sign in (1., -1.):
    speeds = corner_speed(sign / np.linspace(3., 500., 300), 1.9, 0.)
    assert speeds.min() == CORNER_MIN_SPEED and np.all(np.diff(speeds) >= 0.)
  assert corner_speed(1 / 20., 1.9, -3.) == CORNER_MIN_SPEED                        # a bank that takes all of the limit
  assert corner_speed(0., 1.9, 0.) > 100.


def test_no_warning_for_tight_corners():
  # removed 2026-12-22: a corner past the 300 torque cap no longer warns
  assert drive(EquinoxCornerWarning(), 4., angle=30.) == 0


def test_cutoff():
  kph = MIN_STEER_SPEED * 3.6 + 2.
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120.) == 1
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=5.) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=0.5, angle=120.) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120., lat=False) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120., pressed=True) == 0


def test_early_notice_under_15():
  assert drive(EquinoxCornerWarning(), 1., v_kph=14., accel=-0.5, angle=120.) == 1
  assert drive(EquinoxCornerWarning(), 1., v_kph=14., accel=-0.1, angle=120.) == 0   # steady speed
  assert drive(EquinoxCornerWarning(), 1., v_kph=18., accel=-0.9, angle=120.) == 0   # still too fast for it
  assert drive(EquinoxCornerWarning(), 1., v_kph=18., accel=-3., angle=-120.) == 1   # hard braking
  assert drive(EquinoxCornerWarning(), 1., v_kph=9.5, accel=-0.5, angle=120.) == 0   # already off


def test_ends_with_the_hand_on_or_speeding_up():
  for kw in ({"accel": 0.5}, {"pressed": True}, {"lat": False}):
    w = EquinoxCornerWarning()
    a = {"v_kph": 13., "accel": -0.5, "angle": 120.}
    assert drive(w, 0.5, **a) == 1 and w.active
    drive(w, 0.35, **(a | kw))
    assert not w.active, kw


def test_warns_once_per_slowdown():
  kph = MIN_STEER_SPEED * 3.6 + 2.
  w = EquinoxCornerWarning()
  assert drive(w, 1., v_kph=kph, accel=-0.8, angle=120.) == 1
  assert drive(w, 0.5, v_kph=kph, accel=-0.8, angle=120.) == 0
  assert drive(w, 2.5) == 0
  assert drive(w, 1., v_kph=kph, accel=-0.8, angle=120.) == 1


def limit(w, seconds, v_kph=30., torque=-1., planned=0.035, held=0.0238, lat=True, pressed=False):
  """Voices started. The numbers are the right-hand ramp of 2026-12-31 10:17:41."""
  shown = [w.active] + [w.update(DT, lat, pressed, v_kph / 3.6, torque, planned, held) for _ in range(round(seconds / DT))]
  return sum(b and not a for a, b in zip(shown, shown[1:], strict=False))


def test_the_steering_limit_speaks_at_30_kph():
  w = EquinoxSteerLimit()
  assert limit(w, 0.4) == 0 and limit(w, 0.2) == 1                                  # after half a second
  assert limit(w, 8.) == 0 and w.active                                             # once, the text stays
  assert limit(EquinoxSteerLimit(), 2., torque=1., planned=-0.035, held=-0.0238) == 1


def test_no_voice_while_the_car_follows_or_has_torque_left():
  assert limit(EquinoxSteerLimit(), 5., held=0.0306, planned=0.031) == 0
  assert limit(EquinoxSteerLimit(), 5., torque=-0.9) == 0
  assert limit(EquinoxSteerLimit(), 5., torque=1.) == 0                             # full torque the other way: leaving the corner
  assert limit(EquinoxSteerLimit(), 5., v_kph=12.) == 0                             # little lateral accel
  assert limit(EquinoxSteerLimit(), 5., lat=False) == 0


def test_no_voice_with_the_hand_on_the_wheel():
  w = EquinoxSteerLimit()
  assert limit(w, 3., pressed=True) == 0
  assert limit(w, 1.5) == 0 and limit(w, 1.) == 1                                   # let go of it, and still short
  limit(w, DT, pressed=True)
  assert not w.active


def test_one_voice_per_corner():
  w = EquinoxSteerLimit()
  assert limit(w, 2.) == 1
  assert limit(w, 1., torque=-0.5) == 0 and not w.active
  assert limit(w, 2.) == 0                                                          # the same corner
  assert limit(w, 2.5, torque=-0.5) == 0
  assert limit(w, 2.) == 1                                                          # the next one


T_POINTS = np.linspace(0., 10., 33) ** 2 / 10.


def test_a_curve_opens_only_past_its_tightest_part():
  opening = np.interp(T_POINTS, [0., 4.], [0.015, 0.002])
  assert EquinoxCurveExit.opens(opening, T_POINTS, 8.5, 0.015) and EquinoxCurveExit.opens(-opening, T_POINTS, 8.5, -0.015)
  assert not EquinoxCurveExit.opens(opening[::-1], T_POINTS, 8.5, 0.002)            # tighter ahead
  s_curve = np.where(T_POINTS < 2., 0.012, -0.02)
  assert not EquinoxCurveExit.opens(s_curve, T_POINTS, 8.5, 0.012)                  # and to the other side
  assert not EquinoxCurveExit.opens(opening, T_POINTS, 9.5, 0.015)                  # 1.35 m/s^2: little steering to spare
  assert not EquinoxCurveExit.opens(opening, T_POINTS, 8.5, 0.025)                  # the car still has to turn more than the road


def test_out_of_a_curve_the_gap_counts_twice_but_the_speed_stays():
  e = EquinoxCurveExit()
  assert 9. < e.update(DT, True, 9., 8., 0., 20.) < 10.                                 # comes in over half a second
  for _ in range(20):
    out = e.update(DT, True, 9., 8., 0., 20.)
  assert np.isclose(out, 10.)
  assert e.update(DT, True, 9., 8., -0.5, 20.) == out
  assert np.isclose(e.update(DT, True, 9., 8., 0.2, 20.), 9.4) and e.update(DT, True, 9., 8.4, 0.3, 20.) == 9.   # eases off before it is there
  assert e.update(DT, True, 9., 9., 0., 20.) == 9. and e.update(DT, True, 9., 9.4, 0., 20.) == 9.
  assert e.update(DT, True, 9., 8., 0., 9.3) == 9.3                                     # never past another speed limit
  for _ in range(20):
    out = e.update(DT, False, 9., 8., 0., 20.)
  assert out == 9.
