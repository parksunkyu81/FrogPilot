from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib.equinox_camera_brake import EquinoxCameraBrake
from openpilot.frogpilot.selfdrive.controls.lib.equinox_speed_limiter import SOURCE_ATC, SOURCE_CAMERA, SOURCE_NONE

DT = 0.1


def approach(accel, v_kph=49., left=210., limit=30, notice=None, long_active=True, brake=False, gas=False, source=SOURCE_CAMERA):
  """Drives at a constant acceleration to the camera; the distances at which the notice came."""
  notice, v, told = notice or EquinoxCameraBrake(), v_kph / 3.6, []
  while left > 0. and v > 1.:
    if notice.update(DT, long_active, brake, gas, v, accel, source, limit, left):
      told.append(left)
    left -= v * DT
    v += accel * DT
  return told


def test_downhill_tells_once_and_early():
  told = approach(0.1)
  assert len(told) == 1
  assert told[0] > 120.


def test_coasting_on_the_flat_is_enough():
  assert approach(-0.45) == []
  assert approach(-0.45, v_kph=60., left=250., limit=50) == []


def test_at_or_near_the_limit():
  assert approach(0., v_kph=34.) == []


def test_driver_in_charge():
  assert approach(0.1, long_active=False) == []
  assert approach(0.1, brake=True) == []
  assert approach(0.1, gas=True) == []


def test_only_cameras():
  assert approach(0.1, source=SOURCE_ATC) == []
  assert approach(0.1, source=SOURCE_NONE) == []


def test_short_dropout_does_not_repeat_and_next_camera_does():
  n = EquinoxCameraBrake()
  assert len(approach(0.1, notice=n)) == 1
  n.update(DT, True, False, False, 13.6, 0.1, SOURCE_NONE, 0, 0.)
  assert approach(0.1, left=45., notice=n) == []
  assert len(approach(0.1, notice=n)) == 1   # the distance jumped back up
  for _ in range(40):
    n.update(DT, True, False, False, 13.6, 0.1, SOURCE_NONE, 0, 0.)
  assert len(approach(0.1, notice=n)) == 1


def test_a_moment_is_not_enough():
  n = EquinoxCameraBrake()
  for i in range(60):   # 0.8 s on, 0.2 s of brake
    assert not n.update(DT, True, i % 10 > 7, False, 13.6, 0., SOURCE_CAMERA, 30, 150.)


TestEquinoxCameraBrake = pytest.collect(globals())
