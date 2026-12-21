from types import SimpleNamespace

import numpy as np

from openpilot.frogpilot.controls.lib.equinox_corner import HORIZONS_S, MIN_STEER_SPEED, RIGHT_LAT_ACCEL, EquinoxCornerWarning, corner_lat_accel, plan_at_horizons

DT = 0.05
N = len(HORIZONS_S)
STRAIGHT = [0.] * N


def drive(w, seconds, v_kph=25., curvature=0., accel=0., angle=0., lat=True, pressed=False):
  v = v_kph / 3.6
  return sum(w.update(DT, lat, pressed, v, accel, angle, [curvature] * N, [v] * N) for _ in range(round(seconds / DT)))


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


def test_warns_once_per_corner():
  w = EquinoxCornerWarning()
  assert drive(w, 4., curvature=1 / 25.) == 1
  assert drive(w, 1.) == 0
  assert drive(w, 2., curvature=1 / 25.) == 0  # the same corner
  assert drive(w, 3.) == 0
  assert drive(w, 2., curvature=1 / 25.) == 1


def test_quiet_when_not_needed():
  assert drive(EquinoxCornerWarning(), 3., curvature=1 / 50.) == 0          # 1.0 m/s^2, holds
  assert drive(EquinoxCornerWarning(), 3., curvature=-1 / 25.) == 0         # 1.9 m/s^2 left, holds
  assert drive(EquinoxCornerWarning(), 3., curvature=1 / 25., lat=False) == 0
  assert drive(EquinoxCornerWarning(), 3., curvature=1 / 25., pressed=True) == 0
  assert drive(EquinoxCornerWarning(), 0.1, curvature=1 / 25.) == 0         # one bad model frame or two


def test_cutoff():
  kph = MIN_STEER_SPEED * 3.6 + 2.
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120.) == 1
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=5.) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=0.5, angle=120.) == 0


def test_plan_at_horizons():
  t = [0., 1., 2., 3., 4.]
  model = SimpleNamespace(orientationRate=SimpleNamespace(t=t, z=[0.4] * 5), velocity=SimpleNamespace(t=t, x=[8.] * 5))
  curvatures, speeds = plan_at_horizons(model)
  assert np.allclose(curvatures, 0.05) and np.allclose(speeds, 8.)
  empty = SimpleNamespace(orientationRate=SimpleNamespace(t=[], z=[]), velocity=SimpleNamespace(t=[], x=[]))
  assert plan_at_horizons(empty) == (STRAIGHT, STRAIGHT)
