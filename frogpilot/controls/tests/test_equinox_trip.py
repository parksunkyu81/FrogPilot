import pytest

from openpilot.frogpilot.controls.lib.equinox_trip import COUNTER_SIZE, LITERS_PER_COUNT, EquinoxTrip


def run(trip, start, seconds, v_ego, counter=0, rate=0, can_valid=True):
  for i in range(int(seconds * 100)):
    trip.update(start + i / 100, v_ego, v_ego == 0, can_valid, counter)
    counter = (counter + rate) % COUNTER_SIZE
  return counter


def test_stops_count_neither_time_nor_distance():
  trip = EquinoxTrip()
  run(trip, 0, 60, 0.0)
  assert (trip.moving_time, trip.distance) == (0, 0)
  run(trip, 60, 100, 10.0)
  run(trip, 160, 60, 0.0)
  assert trip.moving_time == pytest.approx(100, abs=0.05)
  assert trip.distance == pytest.approx(1000, abs=0.5)


def test_invalid_can_is_left_out():
  trip = EquinoxTrip()
  run(trip, 0, 10, 10.0, can_valid=False)
  assert trip.moving_time == 0


def test_fuel_counts_while_stopped_and_over_the_wrap():
  trip = EquinoxTrip()
  start = COUNTER_SIZE - 5000
  end = run(trip, 0, 100, 0.0, counter=start, rate=1)
  assert end < start
  assert trip.fuel == pytest.approx(9999 * LITERS_PER_COUNT)


def test_the_first_value_and_a_restarted_counter_are_not_fuel():
  trip = EquinoxTrip()
  trip.update(0, 0, True, True, 0)
  trip.update(1, 0, True, True, 9_000_000)
  assert trip.fuel == 0
  trip.update(2, 0, True, True, 100)
  assert trip.fuel == 0
  trip.update(3, 0, True, True, 300)
  assert trip.fuel == pytest.approx(200 * LITERS_PER_COUNT)


def test_a_gap_adds_at_most_a_second():
  trip = EquinoxTrip()
  trip.update(0, 10, False, True, 0)
  trip.update(50, 10, False, True, 0)
  assert trip.moving_time == 1
