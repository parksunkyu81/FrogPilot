"""Equinox custom: "출발하세요" at a standstill, and its silence with a turn signal on (equinox_green_light.py)"""
from openpilot.common.realtime import DT_MDL

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib.equinox_green_light import EquinoxGreenLight

RED, GREEN = 0., 8.  # m/s the model plans
SECOND = round(1 / DT_MDL)


def spoken(*steps):
  """steps: (seconds, model speed, signal on, waiting) -> frames with the alert, per step"""
  light, counts = EquinoxGreenLight(), []
  for seconds, speed, signal, *waiting in steps:
    counts.append(sum(light.update(DT_MDL, waiting != [False], speed, signal, speed == RED) for _ in range(round(seconds * SECOND))))
  return counts


def test_speaks_half_a_second_after_the_green():
  assert spoken((2, RED, False), (2, GREEN, False)) == [0, 2 * SECOND - 9]


def test_quiet_with_a_signal_and_after_it():
  assert spoken((2, RED, True), (3, GREEN, True), (3, GREEN, False)) == [0, 0, 0]


def test_the_next_green_speaks_again():
  counts = spoken((2, RED, True), (2, GREEN, True), (2, RED, False), (2, GREEN, False))
  assert counts[:3] == [0, 0, 0] and counts[3] > SECOND
  assert spoken((2, RED, True), (2, RED, False), (2, GREEN, False))[2] > SECOND


def test_quiet_without_a_light_or_once_driving():
  assert spoken((3, GREEN, False)) == [0]
  assert spoken((2, RED, False), (.1, RED, False, False), (2, GREEN, False)) == [0, 0, 0]


TestEquinoxGreenLight = pytest.collect(globals())
