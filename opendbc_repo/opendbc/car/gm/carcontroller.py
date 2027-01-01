import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, create_gas_interceptor_command, structs
from opendbc.car.carlog import carlog
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.gm import gmcan
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.gm.values import CAMERA_ACC_CAR, CAR, CC_ONLY_CAR, DBC, CanBus, CarControllerParams, CruiseButtons, GMFlags
from opendbc.car.interfaces import CarControllerBase
from opendbc.safety import ALTERNATIVE_EXPERIENCE

VisualAlert = structs.CarControl.HUDControl.VisualAlert
NetworkLocation = structs.CarParams.NetworkLocation
LongCtrlState = structs.CarControl.Actuators.LongControlState

# Camera cancels up to 0.1s after brake is pressed, ECM allows 0.5s
CAMERA_CANCEL_DELAY_FRAMES = 10
# Enforce a minimum interval between steering messages to avoid a fault
MIN_STEER_MSG_INTERVAL_MS = 15

# Equinox custom: after steering switches off, keep sending at the active rate for this long. At the inactive rate
# the release could reach the EPS 100 ms after the last torque, which faulted it under 10 km/h (2026-12-24)
EQUINOX_RELEASE_FRAMES = 50

# Equinox custom: no steering torque until the panda lets it through (equinox_steer_ready). When the comma 3 comes up in a moving car,
# the torque was ramped up before the panda was in its GM mode. It refused those messages and went back to 0 for its rate limit, so every
# later one was more than STEER_DELTA_UP away and refused, too. The EPS got no steering message for 0.44-0.55 s and faulted for 1 s:
# 5 of the 7 moving starts in the 12-24..01-01 drives, in the other two it was 0.04-0.08 s. The panda's limits are as they were.

# FrogPilot variables
BRAKE_PITCH_FACTOR_BP = [5., 10.]
BRAKE_PITCH_FACTOR_V = [0., 1.]
LONGITUDINAL_STEP = 4
PITCH_DEADZONE = 0.01
PITCH_FILTER_TIME_CONSTANT = 0.09 * LONGITUDINAL_STEP

# Equinox custom: comma pedal limits carried over from the 0.8.14 fork
# - the command never goes above 0.85 (0.8.14 clipped here for economy)
# - no automatic pedal below 1 km/h: the driver starts the car from a stop, unless
#   "Comma Pedal Auto Launch From Stop" is On (EQUINOX_STANDSTILL_* below)
EQUINOX_PEDAL_MAX = 0.85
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
# - (TASK-371) the pedal starts at EQUINOX_STANDSTILL_PEDAL_START instead of 0: 12-16/17 drives, the car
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

# Equinox custom: slope feedforward on the comma pedal (TASK-373). FrogPilot's LongPitch adds g * pitch to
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


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.start_time = 0.
    self.apply_torque_last = 0
    self.apply_gas = 0
    self.apply_brake = 0
    # Equinox custom: the comma pedal command last sent, reported as actuatorsOutput.gas for the HUD
    self.equinox_pedal_out = 0.
    self.last_steer_frame = 0
    self.equinox_release_until = 0  # frame, see EQUINOX_RELEASE_FRAMES
    self.equinox_steer_started = False   # the panda has let steering torque through, see equinox_steer_ready
    self.equinox_steer_loopback_ts = 0   # the newest steering message that had come back when the last one was sent
    self.last_button_frame = 0
    self.cancel_counter = 0

    self.lka_steering_cmd_counter = 0
    self.lka_icon_status_last = (False, False)

    self.params = CarControllerParams(self.CP)

    self.packer_pt = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.packer_obj = CANPacker(DBC[self.CP.carFingerprint][Bus.radar])
    self.packer_ch = CANPacker(DBC[self.CP.carFingerprint][Bus.chassis])

    # FrogPilot variables
    self.send_main_off = self.CP.carFingerprint in CAMERA_ACC_CAR

    self.pitch = FirstOrderFilter(0., PITCH_FILTER_TIME_CONSTANT, DT_CTRL * LONGITUDINAL_STEP)
    self.equinox_pitch = FirstOrderFilter(0., EQUINOX_PITCH_TAU_S, DT_CTRL * LONGITUDINAL_STEP)  # see EQUINOX_PITCH_FF

    # Equinox custom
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

  def equinox_steer_ready(self, loopback_ts: int) -> bool:
    """May the steering message that is about to be sent carry torque? loopback_ts: when the newest one came back, 0 before the first.
    Until one with torque has come back, each one without an answer is followed by one with no torque, and the ramp starts again from 0:
    the panda can let that one through and still refuse torque, as long as it has not heard all the messages it checks."""
    if not self.equinox_steer_started:
      passed = loopback_ts != self.equinox_steer_loopback_ts
      self.equinox_steer_loopback_ts = loopback_ts
      if not passed:
        return False
      self.equinox_steer_started = self.apply_torque_last != 0
    return True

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
    return float(CarController.calc_pedal_command(accel, v_ego, True, slope_accel))

  @staticmethod
  def equinox_engine_brake_holds(accel: float, v_ego: float, pitch: float, strength: float, depth: float) -> bool:
    """For controlsd: does this accel command ask for more pedal than engine braking allows?"""
    return CarController.equinox_slope_pedal(accel, v_ego, pitch) > equinox_engine_brake_ceiling(v_ego, pitch, strength, depth)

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

  # OPGM variables
  @staticmethod
  def calc_pedal_command(accel: float, v_ego: float, equinox: bool = False, slope_accel: float = 0.) -> float:
    if accel < -0.5:
      pedal_gas = 0
    else:
      if equinox:
        pedaloffset = np.interp(v_ego, EQUINOX_PEDAL_OFFSET_BP, EQUINOX_PEDAL_OFFSET_V)
        pedal_gain = EQUINOX_PEDAL_GAIN
      else:
        pedaloffset = np.interp(v_ego, [0., 3, 6, 30], [0.10, 0.175, 0.240, 0.240])
        pedal_gain = 0.6
      # Equinox custom: slope_accel is the grade feedforward (EQUINOX_PITCH_FF), 0 elsewhere
      pedal_gas = np.clip((pedaloffset + (accel + slope_accel) * pedal_gain), 0.0, 1.0)

    return pedal_gas

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    hud_alert = hud_control.visualAlert
    hud_v_cruise = hud_control.setSpeed
    if hud_v_cruise > 70:
      hud_v_cruise = 0

    # Send CAN commands.
    can_sends = []

    # Steering (Active: 50Hz, inactive: 10Hz)
    steer_step = self.params.STEER_STEP if CC.latActive else self.params.INACTIVE_STEER_STEP
    if self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC:
      if CC.latActive:
        self.equinox_release_until = self.frame + EQUINOX_RELEASE_FRAMES
      elif self.frame <= self.equinox_release_until:
        steer_step = self.params.STEER_STEP

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Also send at 50Hz:
      # - on startup, first few msgs are blocked
      # - until we're in sync with camera so counters align when relay closes, preventing a fault.
      #   openpilot can subtly drift, so this is activated throughout a drive to stay synced
      out_of_sync = self.lka_steering_cmd_counter % 4 != (CS.cam_lka_steering_cmd_counter + 1) % 4
      if CS.loopback_lka_steering_cmd_ts_nanos == 0 or out_of_sync:
        steer_step = self.params.STEER_STEP

    self.lka_steering_cmd_counter += 1 if CS.loopback_lka_steering_cmd_updated else 0

    # Avoid GM EPS faults when transmitting messages too close together: skip this transmit if we
    # received the ASCMLKASteeringCmd loopback confirmation too recently
    last_lka_steer_msg_ms = (now_nanos - CS.loopback_lka_steering_cmd_ts_nanos) * 1e-6
    if (self.frame - self.last_steer_frame) >= steer_step and last_lka_steer_msg_ms > MIN_STEER_MSG_INTERVAL_MS:
      # Initialize ASCMLKASteeringCmd counter using the camera until we get a msg on the bus
      if CS.loopback_lka_steering_cmd_ts_nanos == 0:
        self.lka_steering_cmd_counter = CS.pt_lka_steering_cmd_counter + 1

      lat_active = CC.latActive
      if self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC:
        lat_active &= self.equinox_steer_ready(CS.loopback_lka_steering_cmd_ts_nanos)

      if lat_active:
        new_torque = int(round(actuators.torque * self.params.STEER_MAX))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)
      else:
        apply_torque = 0

      self.last_steer_frame = self.frame
      self.apply_torque_last = apply_torque
      idx = self.lka_steering_cmd_counter % 4
      can_sends.append(gmcan.create_steering_control(self.packer_pt, CanBus.POWERTRAIN, apply_torque, idx, lat_active))

    if self.CP.openpilotLongitudinalControl:
      # Gas/regen, brakes, and UI commands - all at 25Hz
      if self.frame % 4 == 0:
        stopping = actuators.longControlState == LongCtrlState.stopping
        interceptor_gas_cmd = 0

        # FrogPilot variables
        accel = actuators.accel
        brake_accel = actuators.accel
        equinox_slope_accel = 0.
        if len(CC.orientationNED) == 3:
          self.pitch.update(CC.orientationNED[1])
          self.equinox_pitch.update(CC.orientationNED[1])
          # not gated on long_pitch: FrogPilot forces that off (and hides its menu) on CC-only GM cars like this
          # one, so the 12-17 evening drives (5c9466a2) never got the feedforward (TASK-377)
          if getattr(self.frogpilot_toggles, "equinox_pedal", False):
            equinox_slope_accel = EQUINOX_PITCH_FF * ACCELERATION_DUE_TO_GRAVITY * apply_deadzone(self.equinox_pitch.x, PITCH_DEADZONE)
          if self.frogpilot_toggles.long_pitch:
            accel_due_to_pitch = ACCELERATION_DUE_TO_GRAVITY * apply_deadzone(self.pitch.x, PITCH_DEADZONE)
            accel += accel_due_to_pitch
            brake_accel += accel_due_to_pitch * np.interp(CS.out.vEgo, BRAKE_PITCH_FACTOR_BP, BRAKE_PITCH_FACTOR_V)

        if not CC.longActive:
          # ASCM sends max regen when not enabled
          self.apply_gas = self.params.INACTIVE_REGEN
          self.apply_brake = 0
        else:
          self.apply_gas = float(np.interp(accel, self.params.GAS_LOOKUP_BP, self.params.GAS_LOOKUP_V))
          self.apply_brake = int(round(np.interp(brake_accel, self.params.BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V)))
          # Don't allow any gas above inactive regen while stopping
          # FIXME: brakes aren't applied immediately when enabling at a stop
          if stopping:
            self.apply_gas = self.params.INACTIVE_REGEN

          # OPGM variables
          if self.CP.carFingerprint in CC_ONLY_CAR:
            # gas interceptor only used for full long control on cars without ACC
            interceptor_gas_cmd = self.calc_pedal_command(actuators.accel, CS.out.vEgo,
                                                          self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC,
                                                          equinox_slope_accel)

        # FrogPilot variables
        if self.CP.enableGasInterceptorDEPRECATED and self.apply_gas > self.params.INACTIVE_REGEN and CS.out.cruiseState.standstill:
          interceptor_gas_cmd = self.params.SNG_INTERCEPTOR_GAS
          self.apply_brake = 0
          self.apply_gas = self.params.INACTIVE_REGEN

        # Equinox custom: applied last so it also covers the standstill command above
        if self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC:
          if CS.out.vEgo < EQUINOX_PEDAL_MIN_SPEED:
            interceptor_gas_cmd = 0
          # 0.8.14 launch assist: only while openpilot drives the pedal, never below 1 km/h
          launch = (self.equinox_launch_active and CC.longActive and CS.out.vEgo >= EQUINOX_PEDAL_MIN_SPEED and
                    not CS.out.gasPressed and not CS.out.brakePressed and not CS.equinox_main_paused)
          interceptor_gas_cmd = min(interceptor_gas_cmd, EQUINOX_PEDAL_MAX)
          launch_pedal = 0.
          if launch:
            launch_pedal = min(equinox_launch_pedal(interceptor_gas_cmd, actuators.accel, CS.out.vEgo,
                                                    self.equinox_launch_factor, self.equinox_launch_floor,
                                                    self.equinox_launch_cap), EQUINOX_PEDAL_MAX)
          # standstill auto launch (On only): the planner's GO, never with a foot on a pedal or MAIN paused
          standstill_go = (bool(getattr(self.frogpilot_toggles, "equinox_standstill_launch", False)) and
                           self.equinox_standstill_go and self.equinox_launch_active and CC.longActive and
                           not CS.out.gasPressed and not CS.out.brakePressed and not CS.equinox_main_paused)
          launch_pedal = max(launch_pedal, self.equinox_standstill_pedal(standstill_go, CS.out.vEgo, CS.out.brakePressed))
          # MAIN on pauses the pedal like the brake does, with the same gentle return
          interceptor_gas_cmd = self.equinox_pedal_limit(interceptor_gas_cmd, CS.out.brakePressed or CS.equinox_main_paused,
                                                         CS.out.vEgo, actuators.accel, CC.longActive, launch_pedal, CS.out.gasPressed)

        idx = (self.frame // 4) % 4

        at_full_stop = CC.longActive and CS.out.standstill
        near_stop = CC.longActive and (abs(CS.out.vEgo) < self.params.NEAR_STOP_BRAKE_PHASE)
        if self.CP.flags & GMFlags.CC_LONG.value:
          if CC.longActive and CS.out.vEgo > self.CP.minEnableSpeed:
            # Using extend instead of append since the message is only sent intermittently
            can_sends.extend(gmcan.create_gm_cc_spam_command(self.packer_pt, self, CS, actuators))
        if self.CP.enableGasInterceptorDEPRECATED:
          can_sends.append(create_gas_interceptor_command(self.packer_pt, interceptor_gas_cmd, idx))
          self.equinox_pedal_out = float(interceptor_gas_cmd)
        if self.CP.carFingerprint not in CC_ONLY_CAR:
          friction_brake_bus = CanBus.CHASSIS
          # GM Camera exceptions
          # TODO: can we always check the longControlState?
          if self.CP.networkLocation == NetworkLocation.fwdCamera:
            at_full_stop = at_full_stop and stopping
            friction_brake_bus = CanBus.POWERTRAIN

          # FrogPilot variables
          if self.CP.autoResumeSng:
            at_full_stop = False

          if CC.cruiseControl.resume and CS.out.cruiseState.standstill and self.frogpilot_toggles.volt_sng:
            acc_engaged = False
          else:
            acc_engaged = CC.enabled

          # GasRegenCmdActive needs to be 1 to avoid cruise faults. It describes the ACC state, not actuation
          can_sends.append(gmcan.create_gas_regen_command(self.packer_pt, CanBus.POWERTRAIN, self.apply_gas, idx, acc_engaged, at_full_stop))
          can_sends.append(gmcan.create_friction_brake_command(self.packer_ch, friction_brake_bus, self.apply_brake,
                                                             idx, CC.enabled, near_stop, at_full_stop, self.CP))

          # Send dashboard UI commands (ACC status)
          send_fcw = hud_alert == VisualAlert.fcw
          can_sends.append(gmcan.create_acc_dashboard_command(self.packer_pt, CanBus.POWERTRAIN, CC.enabled,
                                                              hud_v_cruise * CV.MS_TO_KPH, hud_control, send_fcw))

      # Radar needs to know current speed and yaw rate (50hz),
      # and that ADAS is alive (10hz)
      if not self.CP.radarUnavailable and self.CP.networkLocation == NetworkLocation.gateway:
        tt = self.frame * DT_CTRL
        time_and_headlights_step = 10
        if self.frame % time_and_headlights_step == 0:
          idx = (self.frame // time_and_headlights_step) % 4
          can_sends.append(gmcan.create_adas_time_status(CanBus.OBSTACLE, int((tt - self.start_time) * 60), idx))
          can_sends.append(gmcan.create_adas_headlights_status(self.packer_obj, CanBus.OBSTACLE))

        speed_and_accelerometer_step = 2
        if self.frame % speed_and_accelerometer_step == 0:
          idx = (self.frame // speed_and_accelerometer_step) % 4
          can_sends.append(gmcan.create_adas_steering_status(CanBus.OBSTACLE, idx))
          can_sends.append(gmcan.create_adas_accelerometer_speed_status(CanBus.OBSTACLE, abs(CS.out.vEgo), idx))

      if self.CP.networkLocation == NetworkLocation.gateway and self.frame % self.params.ADAS_KEEPALIVE_STEP == 0:
        can_sends += gmcan.create_adas_keepalive(CanBus.POWERTRAIN)

      # OPGM variables
      # Pedal interceptor: always send CANCEL when cruise is on
      pedal_cancel = (self.CP.flags & GMFlags.PEDAL_LONG.value) and CS.out.cruiseState.enabled
      cc_cancel = (self.CP.flags & GMFlags.CC_LONG.value) and CC.cruiseControl.cancel
      if (pedal_cancel or cc_cancel) and (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
        self.last_button_frame = self.frame
        can_sends.append(gmcan.create_buttons(self.packer_pt, self.CP, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.CANCEL))

    else:
      # While car is braking, cancel button causes ECM to enter a soft disable state with a fault status.
      # A delayed cancellation allows camera to cancel and avoids a fault when user depresses brake quickly
      self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

      # Stock longitudinal, integrated at camera
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
        if self.cancel_counter > CAMERA_CANCEL_DELAY_FRAMES:
          self.last_button_frame = self.frame
          can_sends.append(gmcan.create_buttons(self.packer_pt, self.CP, CanBus.CAMERA, CS.buttons_counter, CruiseButtons.CANCEL))

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Silence "Take Steering" alert sent by camera, forward PSCMStatus with HandsOffSWlDetectionStatus=1
      if self.frame % 10 == 0:
        can_sends.append(gmcan.create_pscm_status(self.packer_pt, CanBus.CAMERA, CS.pscm_status))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    # Equinox custom: with the comma pedal the HUD's 페달 신호 tile shows the pedal command (0..0.85), as in 0.8.14
    equinox_pedal = self.CP.carFingerprint == CAR.CHEVROLET_EQUINOX_CC and self.CP.enableGasInterceptorDEPRECATED
    new_actuators.gas = self.equinox_pedal_out if equinox_pedal else self.apply_gas
    new_actuators.brake = self.apply_brake

    self.frame += 1

    # FrogPilot variables
    if CC.enabled or CS.cruise_main_off_seen or CS.out.cruiseState.enabled:
      self.send_main_off = False

    if CS.loopback_lka_steering_cmd_ts_nanos != 0 and self.send_main_off:
      if CS.out.cruiseState.available and self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL:
        can_sends.append(gmcan.create_buttons(self.packer_pt, self.CP, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.MAIN))

      self.send_main_off = False

    return new_actuators, can_sends
