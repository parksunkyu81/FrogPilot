#!/usr/bin/env python3
# Equinox custom: this drive's moving time, distance and fuel, for the trip summary shown in P
# (frogpilot/ui/qt/onroad/equinox_trip_summary.cc). Starts at zero with every ignition on.

# EquinoxFuelUsed.FuelCounter only counts up, in 24 bits, about 4 times a second. The scale is
# inferred from the logs, not documented: it fits OBD PID 0x9D (fuel rate, g/s) with diesel's density.
# To calibrate: multiply by (cluster km/L shown by openpilot) / (km/L shown by the cluster).
LITERS_PER_COUNT = 2 ** -23
COUNTER_SIZE = 1 << 24
MAX_COUNTER_STEP = 1 << 20  # 0.125 L between two messages is no fuel use but a restarted counter

MAX_DT = 1.0  # s


class EquinoxTrip:
  def __init__(self):
    self.moving_time = 0.0  # s
    self.distance = 0.0     # m
    self.fuel = 0.0         # L, 0 until some is used

    self.previous_counter = 0
    self.previous_time = None

  def update(self, now, v_ego, standstill, can_valid, fuel_counter):
    dt = min(max(now - self.previous_time, 0.0), MAX_DT) if self.previous_time is not None else 0.0
    self.previous_time = now

    if can_valid and not standstill:
      self.moving_time += dt
      self.distance += max(v_ego, 0.0) * dt

    # 0: no message yet
    if fuel_counter > 0:
      if self.previous_counter > 0:
        step = (fuel_counter - self.previous_counter) % COUNTER_SIZE
        if step <= MAX_COUNTER_STEP:
          self.fuel += step * LITERS_PER_COUNT
      self.previous_counter = fuel_counter
