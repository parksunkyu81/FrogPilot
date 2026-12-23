import numpy as np

from openpilot.frogpilot.controls.lib.equinox_corner import MIN_STEER_SPEED, RIGHT_LAT_ACCEL, EquinoxCornerWarning, corner_geometric_lat_accel, corner_lat_accel, far_curvature_gain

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
