#ifndef SAFETY_LONGITUDINAL_H
#define SAFETY_LONGITUDINAL_H

#include "opendbc/safety/declarations.h"

bool get_longitudinal_allowed(void) {
  // Equinox custom: with brake pause, controls stay allowed through a brake press,
  // so longitudinal actuation has to be refused here for as long as the brake is pressed
  const bool brake_pauses_long = (safety_setup.alternative_experience & ALT_EXP_BRAKE_PAUSES_LONG) != 0;
  const bool brake_paused = brake_pauses_long && (safety.brake_pressed || safety.brake_pressed_prev);

  return safety.controls_allowed && !safety.gas_pressed_prev && !brake_paused;
}

// Safety checks for longitudinal actuation
static bool longitudinal_accel_checks(int desired_accel, const LongitudinalLimits limits) {
  bool accel_valid = get_longitudinal_allowed() && !safety_max_limit_check(desired_accel, limits.max_accel, limits.min_accel);
  bool accel_inactive = desired_accel == limits.inactive_accel;
  return !(accel_valid || accel_inactive);
}

static bool longitudinal_speed_checks(int desired_speed, const LongitudinalLimits limits) {
  return !get_longitudinal_allowed() && (desired_speed != limits.inactive_speed);
}

static bool longitudinal_gas_checks(int desired_gas, const LongitudinalLimits limits) {
  bool gas_valid = get_longitudinal_allowed() && !safety_max_limit_check(desired_gas, limits.max_gas, limits.min_gas);
  bool gas_inactive = desired_gas == limits.inactive_gas;
  return !(gas_valid || gas_inactive);
}

static bool longitudinal_brake_checks(int desired_brake, const LongitudinalLimits limits) {
  const bool inactive_brake_violation = !get_longitudinal_allowed() && (desired_brake != 0);
  const bool brake_limit_violation = desired_brake > limits.max_brake;
  return inactive_brake_violation || brake_limit_violation;
}

#endif  // SAFETY_LONGITUDINAL_H
