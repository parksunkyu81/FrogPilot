from openpilot.common.test import OpenpilotTestCase

from openpilot.frogpilot.selfdrive.controls.lib.equinox_trip import COUNTER_SIZE, CUT_OFF_TIME, CUT_ON_TIME, LITERS_PER_COUNT, EquinoxTrip


def run(trip, start, seconds, v_ego, counter=0, rate=0, can_valid=True):
  for i in range(int(seconds * 100)):
    trip.update(start + i / 100, v_ego, v_ego == 0, can_valid, counter)
    counter = (counter + rate) % COUNTER_SIZE
  return counter


def cut(trip, start, seconds, fuel_cut, v_ego=10.0, can_valid=True):
  shown = []
  for i in range(int(seconds * 100)):
    trip.update(start + i / 100, v_ego, v_ego == 0, can_valid, 0, fuel_cut)
    shown.append(trip.fuel_cut)
  return shown


class TestEquinoxTrip(OpenpilotTestCase):
  def test_stops_count_neither_time_nor_distance(self):
    trip = EquinoxTrip()
    run(trip, 0, 60, 0.0)
    assert (trip.moving_time, trip.distance) == (0, 0)
    run(trip, 60, 100, 10.0)
    run(trip, 160, 60, 0.0)
    assert abs(trip.moving_time - 100) <= 0.05
    assert abs(trip.distance - 1000) <= 0.5

  def test_invalid_can_is_left_out(self):
    trip = EquinoxTrip()
    run(trip, 0, 10, 10.0, can_valid=False)
    assert trip.moving_time == 0

  def test_fuel_counts_while_stopped_and_over_the_wrap(self):
    trip = EquinoxTrip()
    start = COUNTER_SIZE - 5000
    end = run(trip, 0, 100, 0.0, counter=start, rate=1)
    assert end < start
    assert abs(trip.fuel - 9999 * LITERS_PER_COUNT) < 1e-6

  def test_the_first_value_and_a_restarted_counter_are_not_fuel(self):
    trip = EquinoxTrip()
    trip.update(0, 0, True, True, 0)
    trip.update(1, 0, True, True, 9_000_000)
    assert trip.fuel == 0
    trip.update(2, 0, True, True, 100)
    assert trip.fuel == 0
    trip.update(3, 0, True, True, 300)
    assert abs(trip.fuel - 200 * LITERS_PER_COUNT) < 1e-6

  def test_a_gap_adds_at_most_a_second(self):
    trip = EquinoxTrip()
    trip.update(0, 10, False, True, 0)
    trip.update(50, 10, False, True, 0)
    assert trip.moving_time == 1

  def test_fuel_cut_shows_after_a_moment_and_stays_one(self):
    trip = EquinoxTrip()
    assert not any(cut(trip, 0, 5, False))
    assert abs(cut(trip, 5, 3, True).index(True) - CUT_ON_TIME * 100) <= 1
    assert abs(cut(trip, 8, 3, False).index(False) - CUT_OFF_TIME * 100) <= 1

  def test_fuel_cut_flicker_neither_shows_nor_hides(self):
    trip = EquinoxTrip()
    cut(trip, 0, 5, False)
    assert not any(cut(trip, 5, CUT_ON_TIME - 0.05, True))
    assert not any(cut(trip, 6, 5, False))
    cut(trip, 11, 3, True)
    assert all(cut(trip, 14, CUT_OFF_TIME - 0.05, False))
    assert all(cut(trip, 14.5, 3, True))

  def test_fuel_cut_time_is_part_of_the_moving_time(self):
    trip = EquinoxTrip()
    cut(trip, 0, 80, False)
    cut(trip, 80, 20, True)
    cut(trip, 100, 30, True, v_ego=0.0)
    cut(trip, 130, 10, True, can_valid=False)
    assert abs(trip.moving_time - 100) <= 0.05
    assert abs(trip.fuel_cut_time - 20) <= 0.05

  def test_brake_presses_count_once_and_only_while_moving(self):
    trip = EquinoxTrip()
    def brake(now, pressed, standstill=False, can_valid=True):
      trip.update(now, 10.0, standstill, can_valid, 0, brake_pressed=pressed)
    for i, pressed in enumerate([False, True, True, False, True, False]):
      brake(i / 100, pressed)
    assert trip.brakes == 2
    brake(1.0, True, standstill=True)      # pressed at a standstill, and still held as the car creeps
    brake(1.1, True)
    assert trip.brakes == 2
    brake(1.2, True, can_valid=False)
    brake(1.3, False, can_valid=False)
    brake(1.4, True)
    assert trip.brakes == 2
