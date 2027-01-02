"""Equinox custom: the comma pedal of the 2020 Equinox (diesel, no ACC), as driven on openpilot 0.10.3's equinox-custom.

It can only press the gas or let it go: the car has no brakes or regen openpilot can use. The plan's acceleration becomes a
pedal position here, with the rate limits, the pause after a brake, the launch assist and the engine braking ceiling.
"""
import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.gm.values import PEDAL_MAX

LONGITUDINAL_STEP = 4
PITCH_DEADZONE = 0.01

# Equinox custom: comma pedal limits carried over from the 0.8.14 fork
# - the command never goes above PEDAL_MAX, 0.65: the panda of openpilot 1.0 blocks more. 0.85 until then, but the
#   most the car was ever sent in the logs of the comma 3 is 0.50
# - no automatic pedal below 1 km/h: the driver starts the car from a stop, unless
#   "Comma Pedal Auto Launch From Stop" is On (EQUINOX_STANDSTILL_* below)
EQUINOX_PEDAL_MAX = PEDAL_MAX
EQUINOX_PEDAL_MIN_SPEED = 1. * CV.KPH_TO_MS

# Equinox custom: standstill auto launch (EquinoxStandstillLaunch On). The planner's 0.8.14
# standstill rules (frogpilot/controls/lib/equinox_launch.py) decide the GO: a lead that stood in
# front of the car is pulling away, the model's plan agrees, no red light / stop / veto. Here the
# pedal is sent below 1 km/h only while that GO lasts, and a watchdog makes sure it never pushes
# against a car that does not move:
# - the pedal is the 0.8.14 launch floor (floor x 0.186) kept within 0.16-0.22. Auto Hold releases
#   under the driver's foot at 0.10-0.21 (2026-12-15 rlogs, 14 stops), 0.8.14 launched at 0.15-0.19
# - it rises at 0.5/s from 0.10, so 0.16 is reached in about 0.1 s
# - not moving 1.5 s after the GO: one step to 0.24 (a slope or a slow Auto Hold release)
# - still not moving after 3.0 s: the pedal goes to 0 and the auto launch gives up until the
#   driver brakes or moves the car; the driver starts the car with the gas as before
# - brake, gas, MAIN pause, disengage or the GO ending drop it at once (no ramp down)
# - the pedal starts at EQUINOX_STANDSTILL_PEDAL_START instead of 0: 12-16/17 drives, the car
#   rolled 0.85 s (median, 41 auto launches) after the pedal passed 0.10 whatever came before, and the 0.5/s
#   rise spent 0.2 s getting there; the driver's own launches took 0.8 s from the press. 0.10 is the lowest
#   pedal Auto Hold was seen to release at, and it is sent only once GO is out, never before.
EQUINOX_STANDSTILL_PEDAL_START = 0.10
EQUINOX_STANDSTILL_PEDAL_MIN = 0.16
EQUINOX_STANDSTILL_PEDAL_MAX = 0.22
EQUINOX_STANDSTILL_PEDAL_STALL = 0.24
EQUINOX_STANDSTILL_RISE_PER_S = 0.5
EQUINOX_STANDSTILL_STALL_S = 1.5
EQUINOX_STANDSTILL_GIVE_UP_S = 3.0

# Equinox custom: after a brake release or MAIN switched off (both only pause longitudinal on this car)
# the pedal stays off briefly, then rises at half of 0.8.14's free-road rate until it
# has caught up with the request. 0.8.14 logs: a pedal back within 0.3 s of the release
# made the driver brake again.
EQUINOX_POST_BRAKE_HOLD_S = 0.3
EQUINOX_POST_BRAKE_HOLD_LOW_SPEED_S = 0.2
EQUINOX_POST_BRAKE_LOW_SPEED = 8. * CV.KPH_TO_MS
EQUINOX_POST_BRAKE_RAMP_S = 2.0
EQUINOX_POST_BRAKE_RISE_SCALE = 0.5

# Equinox custom: restart assist. The window above also kept the launch assist pedal out for up to 2.2 s after a
# brake release, so behind a lead pulling away in slow traffic the driver pressed the gas. While the launch assist is
# on and the lead has been pulling away for a moment (counted under the brake too), its pedal may come in during the
# window: after the same hold, at a limited rate and up to 0.15. Once in, it stays while the lead is not slower
# than the car, so catching up does not make the pedal dip, and ends for the rest of the window when the car closes in
# or the launch assist cancels. Anything else keeps the window as it is. Replay of 475 releases (12-21..23), 61 changed with no gas press: 0.10 pedal after 1.6 -> 0.9 s;
# the driver braked again within 3 s in 6 of them.
EQUINOX_RESTART_LEAD_V_REL = 0.8      # m/s
EQUINOX_RESTART_CONFIRM_S = 0.2
EQUINOX_RESTART_RISE_PER_S = 0.35
EQUINOX_RESTART_END_V_REL = 0.        # m/s
EQUINOX_RESTART_PEDAL_MAX = 0.15      # the launch pedal's share during the window; the request itself is not capped

# Equinox custom: zero-accel pedal (the OPGM offset). OPGM's 0.24 was set on a Volt; 0.8.14 logs
# on this car (2026-11-21 rlogs) show holding speed on the highway costs 0.15-0.21, so 0.24 alone
# already accelerates. Starting values: below the measured hold, the integrator supplies the rest.
# Refit from FrogPilot drive logs (pedal vs aEgo at steady speed).
EQUINOX_PEDAL_OFFSET_BP = [0., 3., 6., 20., 30.]
EQUINOX_PEDAL_OFFSET_V = [0.058, 0.058, 0.087, 0.156, 0.207]
# 2026-12-16 night refit (no step limit): low speed set to the measured hold (0.058 at 5-15 km/h,
# 0.089 at 20 km/h; 2026-12-16 drives, 190 min). A closed-loop replay of 104 engaged min at gain 0.42
# cuts the 0-15 km/h tracking error 0.242 -> 0.190 m/s^2 (overshoot +0.151 -> +0.075). Highway stays:
# the measured hold there is higher (0.188 at 72, 0.237 at 103 km/h) but the integrator already fills
# it, and raising the knots to it made the replay slightly worse (85+ km/h bias +0.038 -> +0.045).
# History: 12-15 [0.08, 0.12, 0.119, 0.136, 0.18], 12-16 [0.08, 0.102, 0.101, 0.156, 0.207], then
# [0.08, 0.087, 0.092, 0.156, 0.207]; see tuning-log.

# Equinox custom: pedal per m/s^2 of requested acceleration. OPGM uses 0.6 (Volt); the first comma 3
# drive (2026-12-15) measured 0.11-0.21 on this car.
# The command it scales is 0.25 * aTarget + integrator (kf 0.25, kp 0), so the car still follows the
# plan when this drops: 2026-12-16 closed-loop replay of 104 engaged min (incl. 109 km/h) put the
# tracking optimum at 0.41-0.42 for a car lag of 0.2-0.5 s. 0.51 -> 0.42 (-18%, owner's call past the
# 15% step) cuts pedal direction changes ~15% and answers a 0.72 m/s^2 request with 0.71 (0.74 at 0.51).
EQUINOX_PEDAL_GAIN = 0.42

# Equinox custom: slope feedforward on the comma pedal. FrogPilot's LongPitch adds g * pitch to
# the ASCM gas/brake command, which this car does not use; the pedal saw none of it, so the integrator had to
# catch every hill (12-16/17 drives, closed-loop replay: request-vs-car error +0.125 m/s^2 on slopes under -2
# deg, -0.058 above +2 deg). On the comma-pedal Equinox the pedal now adds EQUINOX_PITCH_FF of the grade, from a pitch
# low-passed over EQUINOX_PITCH_TAU_S (the raw one carries body pitch and moved the pedal back and forth).
# Replay of 341 engaged min: 0.25 / 1 s takes those to +0.073 / +0.004 and the overall error 0.1285 ->
# 0.1271, pedal direction changes 8.36 -> 8.55 /min. More (0.5-1.0) overshoots uphill and doubles the
# direction changes. The zero-pedal line (request under -0.5) still reads the plan's own request.
EQUINOX_PITCH_FF = 0.25
EQUINOX_PITCH_TAU_S = 1.0

# Equinox custom: pedal rate limits from 0.8.14's CommaPedalRiseLimiter (pedal units per second).
# card hands over the lead (gap, relative speed) and the comma-pedal level's rise scale from
# frogpilotPlan (frogpilot/controls/lib/equinox_pedal_level.py).
# Rise: 0.12/s close to a lead, up to 0.35/s with room AND the lead pulling away (or no lead /
# lead 45 m+ away), times the level's scale (LOW 0.90, MID 1.15, HIGH 1.40).
EQUINOX_PEDAL_RISE_LEAD_PER_S = 0.12
EQUINOX_PEDAL_RISE_FREE_PER_S = 0.35
EQUINOX_PEDAL_RISE_FREE_GAP_M = 45.
EQUINOX_PEDAL_RISE_GAP_FULL_MARGIN_M = 8.
EQUINOX_PEDAL_RISE_OPENING_FULL_VREL = 0.6  # m/s
EQUINOX_PEDAL_RISE_STANDSTILL_GAP_M = 4.5
EQUINOX_PEDAL_RISE_ROOM_TR_S = 0.9
EQUINOX_PEDAL_RISE_SCALE_DEFAULT = 1.15  # MID, until the first frogpilotPlan arrives
EQUINOX_PEDAL_RISE_SCALE_MIN = 0.5
EQUINOX_PEDAL_RISE_SCALE_MAX = 1.5
# Fall: easing off is softened to 0.6/s, but stays instant for a real deceleration request, a lead
# closing faster than 1 m/s, below 8 km/h, or whenever openpilot is not driving the pedal.
EQUINOX_PEDAL_FALL_PER_S = 0.60
EQUINOX_PEDAL_HARD_DECEL = -0.5  # m/s^2
EQUINOX_PEDAL_FALL_LEAD_CLOSING = -1.0  # m/s
EQUINOX_PEDAL_FALL_MIN_SPEED = 8. * CV.KPH_TO_MS

# Equinox custom: the first part of the comma pedal does nothing. Over 12 km/h the engine reads its accelerator as 0 (0x1A1 byte 6)
# and the car coasts, fuel cut included, up to a command of 0.055-0.065 (12-26..30 drives, 23 of them, 283 engaged min). A rise from
# zero spent 0.25 s in there after a brake. It now starts at 0.05, where the engine still read 0 in over 99% of the time; at 0.055-0.06
# some drives already answer. Replay with this code: the engine sees the pedal 0.60 -> 0.35 s after a brake release, error in the first
# 8 s 0.229 -> 0.202 m/s^2, pedal direction changes the same; 0.5 km/h faster (2.1 at most) when the driver brakes again within 5 s.
EQUINOX_PEDAL_DEAD_ZONE = 0.05
EQUINOX_PEDAL_DEAD_ZONE_MIN_SPEED = 12. * CV.KPH_TO_MS   # slower, the car creeps and was not measured well enough

# Equinox custom: when the driver lets go of the gas, the pedal starts at the hold pedal for the speed and grade (never above the request
# or the engine braking ceiling) instead of at the end of the dead zone. The foot was further down a moment ago, so this is no jolt, but
# from 0.05 the rise took 0.4 s, longer behind a close lead, and the car sagged under a plan that went on. Only for a request of 0 or more
# and for this long after the press: slowing down, the driver often brakes next. Replay of 191 releases over 12 km/h (00000062..6f, the
# second half not looked at before): acceleration missing in the first 3 s 0.24 -> 0.20 m/s^2, at 30-60 km/h 0.6 s after the release
# +0.05 -> +0.26. The first 0.3 s stay: the foot comes off in 0.1 s and the engine answers the new pedal 0.2-0.3 s later.
EQUINOX_GAS_RELEASE_S = 0.5

# Equinox custom: engine braking (frogpilot/controls/lib/equinox_engine_brake.py). The planner's strength (0..1) and depth
# put a ceiling on the pedal: the hold pedal for the grade, less depth x strength of it. It comes down
# at 0.2/s from the pedal in use and never raises the pedal, so every faster fall above still wins. It cannot take the
# pedal off: it stays at half of the level road's hold pedal or more. The launch pedal is not under it (that ends at 25 km/h,
# where this starts). Until 2026-12-25 only uphill counted: 2% down and steeper, the car sped up for 42% of the time it was on.
EQUINOX_ENGINE_BRAKE_FALL_PER_S = 0.2
# The hold pedal of the ceiling: EQUINOX_PEDAL_OFFSET up to 45 km/h, the 12-16/17 measured hold from 58 km/h. The offset is
# lower than that there (the integrator fills it in normal driving, but it is held under the ceiling), so the car lost speed.
# 12-21..23 drives, 50-95 km/h: error 0.102 -> 0.082 m/s^2 (one of the three days got worse, 0.091 -> 0.106).
EQUINOX_ENGINE_BRAKE_HOLD_BP = [0., 3., 6., 12.5, 16.1, 20., 24.2, 28.6]
EQUINOX_ENGINE_BRAKE_HOLD_V = [0.058, 0.058, 0.087, 0.119, 0.156, 0.194, 0.215, 0.244]
EQUINOX_ENGINE_BRAKE_DEPTH_MAX = 0.5
EQUINOX_ENGINE_BRAKE_PITCH_MAX = 0.06   # rad, up and down
# The ceiling counts as holding the pedal down (HUD icon, learners) when the request is this far over it, and for a moment
# after so the icon does not flicker. 70% of the activations never touch the pedal: the plan is already under the ceiling.
EQUINOX_ENGINE_BRAKE_HOLDING_MIN = 0.005   # pedal units
EQUINOX_ENGINE_BRAKE_HOLDING_KEEP_S = 0.5
# Once the ceiling lets go, the pedal came back at the full free-road rate (jerk 1.16 m/s^3 against 0.33 in ordinary
# rises, 12-24 evening drives). With no lead within 45 m it now rises at half of that until it has caught up with the
# request: 0.66 in the replay, 0.3 km/h slower after 2 s. Behind a closer lead the rate is already low and stays as it is.
EQUINOX_ENGINE_BRAKE_RELEASE_SCALE = 0.5
EQUINOX_ENGINE_BRAKE_RELEASE_MAX_S = 3.0
EQUINOX_PEDAL_PER_ACCEL_BP = [0., 5., 10., 20., 30.]   # measured, pedal per m/s^2
EQUINOX_PEDAL_PER_ACCEL_V = [0.10, 0.12, 0.15, 0.20, 0.25]


# Equinox custom: 0.8.14 launch assist (frogpilot/controls/lib/equinox_launch.py). The planner sends
# boost factor, floor and cap in 0.8.14 command units; 0.8.14 turned those into pedal with this
# acc_mult map and no offset, so the same map gives the pedal the 0.8.14 launch actually used
# (floor 0.785 -> 0.146, cap 1.10 -> 0.205). As in 0.8.14 the launch pedal bypasses the rise limit
# (its floor ramp and cap lift carry their own rates) and stays under the cap. Unlike 0.8.14 the cap
# does not clamp FrogPilot's own command, which keeps its normal rise limit: the pedal is the larger
# of the two, so the launch only ever adds (0.8.14 capped everything because it bypassed the limiter
# for everything; capping FrogPilot's own stronger launch made it slower than with the assist off).
EQUINOX_ACC_MULT_BP = [1., 20. * CV.KPH_TO_MS, 30. * CV.KPH_TO_MS, 60. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS, 100. * CV.KPH_TO_MS]
EQUINOX_ACC_MULT_V = [0.186, 0.178, 0.175, 0.170, 0.172, 0.184]
EQUINOX_LAUNCH_FACTOR_MAX = 1.54   # 0.8.14 STOP_ACCEL_BOOST_FACTOR
EQUINOX_LAUNCH_BOOST_MAX_ACCEL = 1.21   # 0.8.14 STOP_ACCEL_BOOST_MAX_ACCEL
EQUINOX_LAUNCH_CAP_MIN = 1.10   # 0.8.14 LAUNCH_ACCEL_CAP
EQUINOX_LAUNCH_CAP_MAX = 1.60   # LAUNCH_ACCEL_CAP + LAUNCH_CAP_LIFT_MAX
EQUINOX_LAUNCH_FLOOR_MAX = 1.00   # 0.8.14 floors: base <= 0.88, lead-matching <= 1.00
EQUINOX_LAUNCH_MAX_SPEED = 25. * CV.KPH_TO_MS


def equinox_launch_pedal(pedal: float, accel: float, v_ego: float, factor: float, floor: float, cap: float) -> float:
  """0.8.14 apply_stop_accel_boost, on the pedal: boost a positive request, floor, cap.

  0.8.14 clipped the pedal car's PID output at 0 (get_pid_accel_limits accel_min 0.0), so its
  "floor only a non-negative request" test always passed: a planner asking for a mild decel at a
  launch (the car usually stops ~4 m behind, the MPC wants 6 m) still got the floor. FrogPilot's
  command goes negative, so the floor is applied whatever its sign; the latch's own guards
  (follow guard, closing and re-stop cancels, FCW) are what keep it off a lead.
  """
  acc_mult = float(np.interp(v_ego, EQUINOX_ACC_MULT_BP, EQUINOX_ACC_MULT_V))
  factor = float(np.clip(factor, 1., EQUINOX_LAUNCH_FACTOR_MAX))
  if accel > 0. and EQUINOX_PEDAL_MIN_SPEED <= v_ego < EQUINOX_LAUNCH_MAX_SPEED:
    pedal = min(pedal * factor, max(pedal, acc_mult * EQUINOX_LAUNCH_BOOST_MAX_ACCEL))
  pedal = max(pedal, acc_mult * float(np.clip(floor, 0., EQUINOX_LAUNCH_FLOOR_MAX)))
  return min(pedal, acc_mult * float(np.clip(cap, EQUINOX_LAUNCH_CAP_MIN, EQUINOX_LAUNCH_CAP_MAX)))


def equinox_pedal_rise_rate(v_ego: float, lead_distance: float, lead_v_rel: float) -> float:
  """0.8.14 pedal_rise_rate: room to the lead and an opening gap both have to be there."""
  if lead_distance <= 0. or lead_distance >= EQUINOX_PEDAL_RISE_FREE_GAP_M:
    return EQUINOX_PEDAL_RISE_FREE_PER_S
  room_gap = EQUINOX_PEDAL_RISE_STANDSTILL_GAP_M + max(v_ego, 0.) * EQUINOX_PEDAL_RISE_ROOM_TR_S
  room = float(np.clip((lead_distance - room_gap) / EQUINOX_PEDAL_RISE_GAP_FULL_MARGIN_M, 0., 1.))
  opening = float(np.clip(lead_v_rel / EQUINOX_PEDAL_RISE_OPENING_FULL_VREL, 0., 1.))
  return EQUINOX_PEDAL_RISE_LEAD_PER_S + (EQUINOX_PEDAL_RISE_FREE_PER_S - EQUINOX_PEDAL_RISE_LEAD_PER_S) * min(room, opening)


def equinox_pedal_soft_fall(v_ego: float, accel: float, lead_distance: float, lead_v_rel: float) -> bool:
  """0.8.14 pedal_fall_rate: may easing off be softened on this frame?"""
  if accel <= EQUINOX_PEDAL_HARD_DECEL or v_ego < EQUINOX_PEDAL_FALL_MIN_SPEED:
    return False
  return not (lead_distance > 0. and lead_v_rel < EQUINOX_PEDAL_FALL_LEAD_CLOSING)


def equinox_engine_brake_ceiling(v_ego: float, pitch: float, strength: float, depth: float) -> float:
  """The highest pedal engine braking allows at this strength (see EQUINOX_ENGINE_BRAKE_*)."""
  grade_accel = ACCELERATION_DUE_TO_GRAVITY * float(np.clip(pitch, -EQUINOX_ENGINE_BRAKE_PITCH_MAX, EQUINOX_ENGINE_BRAKE_PITCH_MAX))
  level_hold = float(np.interp(v_ego, EQUINOX_ENGINE_BRAKE_HOLD_BP, EQUINOX_ENGINE_BRAKE_HOLD_V))
  hold = level_hold + float(np.interp(v_ego, EQUINOX_PEDAL_PER_ACCEL_BP, EQUINOX_PEDAL_PER_ACCEL_V)) * grade_accel
  ceiling = hold * (1. - float(np.clip(depth, 0., EQUINOX_ENGINE_BRAKE_DEPTH_MAX)) * float(np.clip(strength, 0., 1.)))
  return max(ceiling, level_hold * (1. - EQUINOX_ENGINE_BRAKE_DEPTH_MAX))


def apply_deadzone(error, deadzone):
  if error > deadzone:
    error -= deadzone
  elif error < -deadzone:
    error += deadzone
  else:
    error = 0.
  return error


class EquinoxPedalController:
  def __init__(self):
    self.equinox_pitch = FirstOrderFilter(0., EQUINOX_PITCH_TAU_S, DT_CTRL * LONGITUDINAL_STEP)  # see EQUINOX_PITCH_FF
    self.equinox_post_brake = False
    self.equinox_post_brake_t = 0.
    self.equinox_pedal_last = 0.
    self.equinox_gas_release_t = 0.    # s left of EQUINOX_GAS_RELEASE_S
    self.equinox_restart_t = 0.     # seconds the lead has been pulling away
    self.equinox_restart = False    # the launch pedal is let in during this post-brake window
    self.equinox_restart_done = False  # ... and was taken out again: not twice in one window
    self.equinox_rise_scale = EQUINOX_PEDAL_RISE_SCALE_DEFAULT
    self.equinox_lead_distance = 0.
    self.equinox_lead_v_rel = 0.
    self.equinox_launch_active = False
    self.equinox_launch_floor = 0.
    self.equinox_launch_factor = 1.
    self.equinox_launch_cap = EQUINOX_LAUNCH_CAP_MIN
    self.equinox_standstill_go = False
    self.equinox_ss_t = 0.          # seconds the standstill pedal has been out this GO
    self.equinox_ss_pedal = 0.
    self.equinox_ss_off_t = 0.
    self.equinox_ss_gave_up = False  # until the next brake press or until the car moves
    self.equinox_eb_strength = 0.
    self.equinox_eb_depth = 0.
    self.equinox_eb_ceiling = None
    self.equinox_eb_release_t = None   # s since the ceiling let go of a pedal it held down; None: no such return going on
    self.equinox_eb_holding = False    # the ceiling holds the pedal down; card reports it as frogpilotCarState.equinoxEbHolding
    self.equinox_eb_holding_t = 0.     # s left of EQUINOX_ENGINE_BRAKE_HOLDING_KEEP_S

  def set_equinox_launch(self, active: bool, floor: float, factor: float, cap: float, standstill_go: bool = False) -> None:
    """Called by card every frame with frogpilotPlan's 0.8.14 launch assist outputs."""
    self.equinox_launch_active = bool(active)
    self.equinox_launch_floor = float(floor)
    self.equinox_launch_factor = float(factor)
    self.equinox_launch_cap = float(cap)
    self.equinox_standstill_go = bool(standstill_go)

  def equinox_standstill_pedal(self, go: bool, v_ego: float, brake: bool) -> float:
    """Standstill auto launch pedal with its watchdog, at the 25 Hz longitudinal rate (see EQUINOX_STANDSTILL_*)."""
    dt = DT_CTRL * LONGITUDINAL_STEP
    if brake or v_ego >= EQUINOX_PEDAL_MIN_SPEED:
      # a new stop, or the car is moving: the normal pedal and the launch assist take over
      if v_ego >= EQUINOX_PEDAL_MIN_SPEED and self.equinox_ss_t > 0.:
        carlog.warning(f"equinox standstill launch: moving after {self.equinox_ss_t:.2f} s, pedal {self.equinox_ss_pedal:.3f}")
      self.equinox_ss_gave_up = False
      self.equinox_ss_t = 0.
      self.equinox_ss_off_t = 0.
      self.equinox_ss_pedal = 0.
      return 0.
    if not go or self.equinox_ss_gave_up:
      # The pushing time is kept across a short GO gap (a lead wobble), so pulses can never add up
      # to more than GIVE_UP_S against a car that does not move; it only restarts after a 2 s pause.
      self.equinox_ss_off_t += dt
      if self.equinox_ss_off_t > 2.:
        self.equinox_ss_t = 0.
      self.equinox_ss_pedal = 0.
      return 0.

    self.equinox_ss_off_t = 0.
    self.equinox_ss_t += dt
    if self.equinox_ss_t > EQUINOX_STANDSTILL_GIVE_UP_S:
      self.equinox_ss_gave_up = True
      carlog.warning(f"equinox standstill launch: no movement after {EQUINOX_STANDSTILL_GIVE_UP_S:.1f} s, "
                     f"pedal {self.equinox_ss_pedal:.3f}, giving up until the next stop")
      self.equinox_ss_t = 0.
      self.equinox_ss_pedal = 0.
      return 0.

    acc_mult = float(np.interp(v_ego, EQUINOX_ACC_MULT_BP, EQUINOX_ACC_MULT_V))
    target = float(np.clip(acc_mult * self.equinox_launch_floor, EQUINOX_STANDSTILL_PEDAL_MIN, EQUINOX_STANDSTILL_PEDAL_MAX))
    if self.equinox_ss_t > EQUINOX_STANDSTILL_STALL_S:
      target = EQUINOX_STANDSTILL_PEDAL_STALL
    self.equinox_ss_pedal = min(target, max(self.equinox_ss_pedal + EQUINOX_STANDSTILL_RISE_PER_S * dt, EQUINOX_STANDSTILL_PEDAL_START))
    return self.equinox_ss_pedal

  def set_equinox_engine_brake(self, strength: float, depth: float) -> None:
    """Called by card every frame with frogpilotPlan's engine braking; strength 0 lifts the ceiling."""
    self.equinox_eb_strength = float(strength)
    self.equinox_eb_depth = float(depth)

  @staticmethod
  def equinox_slope_pedal(accel: float, v_ego: float, pitch: float) -> float:
    """For controlsd: the pedal this accel command asks for on this slope, before the rate limits."""
    slope_accel = EQUINOX_PITCH_FF * ACCELERATION_DUE_TO_GRAVITY * apply_deadzone(pitch, PITCH_DEADZONE)
    return float(EquinoxPedalController.calc_pedal_command(accel, v_ego, slope_accel))

  @staticmethod
  def equinox_engine_brake_holds(accel: float, v_ego: float, pitch: float, strength: float, depth: float) -> bool:
    """For controlsd: does this accel command ask for more pedal than engine braking allows?"""
    return EquinoxPedalController.equinox_slope_pedal(accel, v_ego, pitch) > equinox_engine_brake_ceiling(v_ego, pitch, strength, depth)

  def set_equinox_plan(self, rise_scale: float, lead_distance: float, lead_v_rel: float) -> None:
    """Called by card every frame with frogpilotPlan's comma-pedal level and lead."""
    if rise_scale > 0.:
      self.equinox_rise_scale = float(np.clip(rise_scale, EQUINOX_PEDAL_RISE_SCALE_MIN, EQUINOX_PEDAL_RISE_SCALE_MAX))
    else:
      self.equinox_rise_scale = EQUINOX_PEDAL_RISE_SCALE_DEFAULT
    self.equinox_lead_distance = max(float(lead_distance), 0.)
    self.equinox_lead_v_rel = float(lead_v_rel)

  def equinox_pedal_limit(self, pedal: float, paused: bool, v_ego: float, accel: float, long_active: bool,
                          launch_pedal: float = 0., gas_pressed: bool = False) -> float:
    """Pedal rate limits and the brake/MAIN pause window, run at the 25 Hz longitudinal rate."""
    dt = DT_CTRL * LONGITUDINAL_STEP
    rise_per_s = self.equinox_rise_scale * equinox_pedal_rise_rate(v_ego, self.equinox_lead_distance, self.equinox_lead_v_rel)
    last = self.equinox_pedal_last
    request = pedal
    if long_active and not paused and pedal > last and v_ego >= EQUINOX_PEDAL_DEAD_ZONE_MIN_SPEED:
      last = max(last, min(pedal, EQUINOX_PEDAL_DEAD_ZONE))   # nothing happens below that: start there. The wait after a brake stays
      if self.equinox_gas_release_t > 0. and not gas_pressed and accel >= 0.:
        last = max(last, min(pedal, equinox_engine_brake_ceiling(v_ego, self.equinox_pitch.x, self.equinox_eb_strength, self.equinox_eb_depth)))
    self.equinox_gas_release_t = 0. if paused else EQUINOX_GAS_RELEASE_S if gas_pressed else max(self.equinox_gas_release_t - dt, 0.)
    if paused or not long_active:
      self.equinox_eb_release_t = None
    elif self.equinox_eb_release_t is not None and self.equinox_eb_strength <= 0.:
      # back from engine braking: gently on a free road, until the pedal has caught up
      self.equinox_eb_release_t += dt
      if self.equinox_lead_distance <= 0. or self.equinox_lead_distance >= EQUINOX_PEDAL_RISE_FREE_GAP_M:
        rise_per_s *= EQUINOX_ENGINE_BRAKE_RELEASE_SCALE
      if pedal <= last + rise_per_s * dt or self.equinox_eb_release_t > EQUINOX_ENGINE_BRAKE_RELEASE_MAX_S:
        self.equinox_eb_release_t = None   # this step reaches the request
    lead_leaving = self.equinox_lead_distance > 0. and self.equinox_lead_v_rel >= EQUINOX_RESTART_LEAD_V_REL
    self.equinox_restart_t = self.equinox_restart_t + dt if lead_leaving else 0.

    if paused:
      self.equinox_post_brake = True
      self.equinox_post_brake_t = 0.
      self.equinox_restart = False
      self.equinox_restart_done = False
      pedal = 0.
    elif self.equinox_post_brake:
      self.equinox_post_brake_t += dt
      hold_s = EQUINOX_POST_BRAKE_HOLD_LOW_SPEED_S if v_ego < EQUINOX_POST_BRAKE_LOW_SPEED else EQUINOX_POST_BRAKE_HOLD_S
      if self.equinox_post_brake_t < hold_s:
        pedal = 0.
      else:
        limit = last + rise_per_s * EQUINOX_POST_BRAKE_RISE_SCALE * dt
        was_on = self.equinox_restart
        self.equinox_restart = (long_active and launch_pedal > 0. and not self.equinox_restart_done and
                                self.equinox_lead_distance > 0. and self.equinox_lead_v_rel > EQUINOX_RESTART_END_V_REL and
                                (was_on or self.equinox_restart_t >= EQUINOX_RESTART_CONFIRM_S - 1e-6))
        self.equinox_restart_done |= was_on and not self.equinox_restart
        if self.equinox_restart:
          pedal = max(pedal, min(launch_pedal, EQUINOX_RESTART_PEDAL_MAX))
          limit = max(limit, last + EQUINOX_RESTART_RISE_PER_S * dt)
        if pedal <= limit:
          # caught up with the request: leave the window once the ramp time is over
          self.equinox_post_brake = self.equinox_post_brake_t < hold_s + EQUINOX_POST_BRAKE_RAMP_S
        else:
          pedal = limit
    elif pedal > last:
      pedal = min(pedal, last + rise_per_s * dt)
    elif pedal < last and long_active and equinox_pedal_soft_fall(v_ego, accel, self.equinox_lead_distance, self.equinox_lead_v_rel):
      # ease off gently: with no brake actuation every small negative request lands on a zero
      # pedal, which felt like a lift-off (0.8.14). Disengaged, a real deceleration request,
      # a closing lead or a crawl still drop the pedal at once.
      pedal = max(pedal, last - EQUINOX_PEDAL_FALL_PER_S * dt)

    self.equinox_eb_holding_t = max(self.equinox_eb_holding_t - dt, 0.) if long_active and not paused else 0.
    if self.equinox_eb_strength > 0. and long_active and not paused:
      ceiling = equinox_engine_brake_ceiling(v_ego, self.equinox_pitch.x, self.equinox_eb_strength, self.equinox_eb_depth)
      start = last if self.equinox_eb_ceiling is None else self.equinox_eb_ceiling
      self.equinox_eb_ceiling = max(ceiling, start - EQUINOX_ENGINE_BRAKE_FALL_PER_S * dt)
      if pedal > self.equinox_eb_ceiling:
        self.equinox_eb_release_t = 0.
        if request > self.equinox_eb_ceiling + EQUINOX_ENGINE_BRAKE_HOLDING_MIN:
          self.equinox_eb_holding_t = EQUINOX_ENGINE_BRAKE_HOLDING_KEEP_S
      elif request <= pedal:
        self.equinox_eb_release_t = None
      pedal = min(pedal, self.equinox_eb_ceiling)
    else:
      self.equinox_eb_ceiling = None
    self.equinox_eb_holding = self.equinox_eb_holding_t > 0.

    if not paused and not self.equinox_post_brake:
      # 0.8.14 launch assist: not rate limited, already capped
      pedal = max(pedal, launch_pedal)

    self.equinox_pedal_last = pedal
    return pedal

  @staticmethod
  def calc_pedal_command(accel: float, v_ego: float, slope_accel: float = 0.) -> float:
    """The pedal for an acceleration, before the rate limits. slope_accel is the grade feedforward (EQUINOX_PITCH_FF)."""
    if accel < -0.5:
      return 0.
    return float(np.clip(np.interp(v_ego, EQUINOX_PEDAL_OFFSET_BP, EQUINOX_PEDAL_OFFSET_V) + (accel + slope_accel) * EQUINOX_PEDAL_GAIN, 0., 1.))

  def update(self, CC, CS) -> float:
    """The pedal to send, 0 to EQUINOX_PEDAL_MAX, at the 25 Hz longitudinal rate."""
    accel, v_ego = CC.actuators.accel, CS.out.vEgo

    slope_accel = 0.
    if len(CC.orientationNED) == 3:
      self.equinox_pitch.update(CC.orientationNED[1])
      slope_accel = EQUINOX_PITCH_FF * ACCELERATION_DUE_TO_GRAVITY * apply_deadzone(self.equinox_pitch.x, PITCH_DEADZONE)

    pedal = 0.
    if CC.longActive and v_ego >= EQUINOX_PEDAL_MIN_SPEED:
      pedal = min(self.calc_pedal_command(accel, v_ego, slope_accel), EQUINOX_PEDAL_MAX)

    # MAIN on pauses the pedal like the brake does, with the same gentle return. So does a pedal that reports a fault
    paused = CS.out.brakePressed or CS.equinox_main_paused or CS.fp_ret.pedalFaulted

    # 0.8.14 launch assist: only while openpilot drives the pedal, never below 1 km/h
    launch = self.equinox_launch_active and CC.longActive and not CS.out.gasPressed and not paused
    launch_pedal = 0.
    if launch and v_ego >= EQUINOX_PEDAL_MIN_SPEED:
      launch_pedal = min(equinox_launch_pedal(pedal, accel, v_ego, self.equinox_launch_factor, self.equinox_launch_floor,
                                              self.equinox_launch_cap), EQUINOX_PEDAL_MAX)
    # standstill auto launch: the planner's GO, which it only gives with EquinoxStandstillLaunch On
    launch_pedal = max(launch_pedal, self.equinox_standstill_pedal(launch and self.equinox_standstill_go, v_ego, CS.out.brakePressed))

    return float(self.equinox_pedal_limit(pedal, paused, v_ego, accel, CC.longActive, launch_pedal, CS.out.gasPressed))
