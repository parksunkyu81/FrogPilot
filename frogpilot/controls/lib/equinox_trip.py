#!/usr/bin/env python3
# Equinox custom: this drive's moving time, distance and fuel, for the trip summary shown in P
# (frogpilot/ui/qt/onroad/equinox_trip_summary.cc). Starts at zero with every ignition on; equinox_trip_history.py keeps it.

# EquinoxFuelUsed.FuelCounter only counts up, in 24 bits, about 4 times a second. The scale is
# inferred from the logs, not documented: it fits OBD PID 0x9D (fuel rate, g/s) with diesel's density.
# To calibrate: multiply by (cluster km/L shown by openpilot) / (km/L shown by the cluster).
LITERS_PER_COUNT = 2 ** -23
COUNTER_SIZE = 1 << 24
MAX_COUNTER_STEP = 1 << 20  # 0.125 L between two messages is no fuel use but a restarted counter

MAX_DT = 1.0  # s

# Fuel cut for the HUD: some are only a few tenths of a second long, and one can drop out for a moment
CUT_ON_TIME = 0.3   # s before it shows
CUT_OFF_TIME = 0.5  # s it stays after the end


class EquinoxTrip:
  def __init__(self):
    self.moving_time = 0.0  # s
    self.distance = 0.0     # m
    self.fuel = 0.0         # L, 0 until some is used
    self.fuel_cut_time = 0.0  # s moving without fuel, every bit of it
    self.fuel_cut = False     # for the HUD
    self.brakes = 0           # times the driver pressed the brake while moving

    self.brake_pressed = False
    self.previous_counter = 0
    self.previous_time = None
    self.cut_changed_at = None

  def update(self, now, v_ego, standstill, can_valid, fuel_counter, fuel_cut=False, brake_pressed=False):
    dt = min(max(now - self.previous_time, 0.0), MAX_DT) if self.previous_time is not None else 0.0
    self.previous_time = now

    if can_valid and not standstill:
      self.moving_time += dt
      self.distance += max(v_ego, 0.0) * dt
      if fuel_cut:
        self.fuel_cut_time += dt

    # The signal does not flicker: of 726 presses one in a thousand came within 0.3 s of the one before
    if can_valid:
      if brake_pressed and not self.brake_pressed and not standstill:
        self.brakes += 1
      self.brake_pressed = brake_pressed

    if fuel_cut == self.fuel_cut:
      self.cut_changed_at = None
    else:
      if self.cut_changed_at is None:
        self.cut_changed_at = now
      if now - self.cut_changed_at >= (CUT_ON_TIME if fuel_cut else CUT_OFF_TIME):
        self.fuel_cut = fuel_cut
        self.cut_changed_at = None

    # 0: no message yet
    if fuel_counter > 0:
      if self.previous_counter > 0:
        step = (fuel_counter - self.previous_counter) % COUNTER_SIZE
        if step <= MAX_COUNTER_STEP:
          self.fuel += step * LITERS_PER_COUNT
      self.previous_counter = fuel_counter
