"""Equinox custom: says that lifting the pedal will not get the car down to a camera's limit in time.

This car cannot brake by itself: before a camera or a school zone openpilot only coasts. Downhill that is not
enough (12-24: 3.8 deg down, 49 -> 53 km/h with the pedal off, 45 km/h at a 30 km/h school zone) and nothing
said so. The notice compares the slowdown still needed with the one the car is making, so it needs no slope or
map. 12-21..12-24 replay: see tuning-log.md. It is not a brake warning for the car ahead: 0.8.14's one failed.
"""
from openpilot.frogpilot.selfdrive.controls.lib.equinox_speed_limiter import SOURCE_CAMERA

KPH = 1. / 3.6

OVER_LIMIT_KPH = 5.     # cluster speed this far over the limit
TARGET_OVER_KPH = 3.    # needed: down to the limit + this
NEED_MIN = 0.3          # m/s^2 still needed; flat road coasting gives about 0.43
NEED_GAP = 0.1          # ... and the car slows this much less than that
MIN_LEFT_M = 15.
CONFIRM_S = 1.
ACCEL_TAU_S = 0.5
NEW_CAMERA_JUMP_M = 50. # the distance goes up this much: another camera
FORGET_S = 3.           # no camera slowdown for this long: the next one is another camera


class EquinoxCameraBrake:
  def __init__(self):
    self.accel = None
    self.confirm_t = 0.
    self.clear_t = 0.
    self.limit = 0
    self.min_left = None   # closest so far to the camera being approached
    self.told = False

  def forget(self):
    self.confirm_t = 0.
    self.min_left = None
    self.told = False

  def update(self, dt, long_active, brake, gas, v_cluster, a_ego, source, limit_kph, left_dist):
    """Speeds in m/s, limit in km/h, left_dist in m. True once per camera, when the driver has to brake."""
    self.accel = a_ego if self.accel is None else self.accel + (a_ego - self.accel) * dt / (ACCEL_TAU_S + dt)

    if source != SOURCE_CAMERA:
      self.confirm_t = 0.
      self.clear_t += dt
      if self.clear_t >= FORGET_S:
        self.forget()
      return False
    self.clear_t = 0.

    if limit_kph != self.limit or (self.min_left is not None and left_dist > self.min_left + NEW_CAMERA_JUMP_M):
      self.forget()
    self.limit = limit_kph
    self.min_left = left_dist if self.min_left is None else min(self.min_left, left_dist)

    # a driver on the brake knows, one on the gas has decided, and with the pedal paused it is their speed
    if not long_active or brake or gas or left_dist <= MIN_LEFT_M or v_cluster <= (limit_kph + OVER_LIMIT_KPH) * KPH:
      self.confirm_t = 0.
      return False

    need = (v_cluster ** 2 - ((limit_kph + TARGET_OVER_KPH) * KPH) ** 2) / (2. * left_dist)
    self.confirm_t = self.confirm_t + dt if need > NEED_MIN and -self.accel < need - NEED_GAP else 0.
    if self.confirm_t >= CONFIRM_S - 1e-6 and not self.told:
      self.told = True
      return True
    return False
