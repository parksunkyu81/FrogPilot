#!/usr/bin/env python3
# Twilsonco's Lateral Neural Network Feedforward Controller
import json
import math
import numpy as np
import os

from collections import deque
from difflib import SequenceMatcher

from cereal import log
from opendbc.car.lateral import FRICTION_THRESHOLD, get_friction
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.pid import PIDController
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.modeld.constants import ModelConstants

from openpilot.frogpilot.common import frogpilot_paths, frogpilot_utilities
from openpilot.frogpilot.controls.lib.equinox_sway_filter import EquinoxSwayFilter

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects we
# use a LOW_SPEED_FACTOR in the error. Additionally, there is
# friction in the steering wheel that needs to be overcome to
# move it at all, this is compensated for too.

# dict used to rename activation functions whose names aren't valid python identifiers
ACTIVATION_FUNCTION_NAMES = {"σ": "sigmoid"}

LOW_SPEED_X = [0, 10, 20, 30]
LOW_SPEED_Y = [12, 3, 1, 0]

LAT_PLAN_MIN_IDX = 5

# Equinox custom (2026-12-17, TASK-346/347): right turns at junctions came out weak.
# 12-16/17 rlogs (77 low-speed turns): on straight roads the PID integrator sits at +0.22..+0.27
# (left, of a 1.0 torque limit), the share of the learned latAccelOffset (-0.23..-0.28 m/s^2) that
# NNFF never feeds forward (useParams is off on this car, and NNFF ignores the offset anyway). The
# integrator is frozen below 5 m/s and with a hand on the wheel, so it carries that +0.2..+0.3 into
# every junction turn: right turns ran at 0.67-0.77 of the limit and reached 81-88% of the requested
# curvature (the driver took the wheel in 30-40% of tight right turns vs 9-13% left), while left
# turns sat at the 1.0 limit. Two changes, Equinox only:
#  1. the learned offset (liveTorqueParameters, liveValid) is fed forward through the car's
#     torque_from_lateral_accel, as latcontrol_torque does, so the integrator stops carrying it on
#     the road. It fades out through a low-speed turn while it holds against it;
#  2. in a low-speed turn (EQX_TURN_*) the integrator runs at EQX_TURN_KI instead of staying frozen,
#     and a value holding against the turn is let go toward 0 (EQX_TURN_RELEASE_PER_S); once the
#     turn is over the integrator eases back to its pre-turn value (EQX_TURN_I_RETURN_PER_S).
# Open-loop check on the same logs (logged inputs through this code): tight right turns 0.71 -> 0.87
# of the limit toward the turn (integrator -0.19 -> 0.00), left turns unchanged at the 1.0 limit.
# Closed-loop effect (how far the car then turns) needs a drive.
EQUINOX_FINGERPRINTS = ("CHEVROLET_EQUINOX", "CHEVROLET_EQUINOX_CC")
EQX_LAT_OFFSET_MAX = 0.5           # m/s^2, clip on the learned offset
EQX_TURN_MIN_SPEED = 5.0 / 3.6     # m/s; below this the integrator stays frozen (stops, creeping)
EQX_TURN_MAX_SPEED = 30.0 / 3.6    # m/s; above this only the normal integrator runs
EQX_TURN_FADE_SPEED = 10.0         # m/s; the offset rule below fades out from EQX_TURN_MAX_SPEED to here
EQX_TURN_MIN_CURVATURE = 0.02      # 1/m (50 m radius): a junction turn, not a lane bend
EQX_TURN_END_CURVATURE = 0.01      # 1/m: the turn is over below this
EQX_TURN_I_RETURN_PER_S = 0.3      # integrator units per second back to the pre-turn value
EQX_TURN_KI = 6.0                  # integrator gain inside a low-speed turn (the PID's own is 0.3)
EQX_TURN_KI_UNWIND = 2.0           # the same once the wheel is past the plan
EQX_TURN_RELEASE_PER_S = 0.8       # integrator units per second: release of a value holding against the turn
EQX_TURN_KP = 1.25                 # proportional gain while the wheel is short of the turn (the PID's own is 1.0)
# 2026-12-22: navigation turns still stopped short. 12-21 and 12-22 rlogs, hands off, plan tighter than
# 50 m, under 30 km/h: 259 s of 433 s were 15% or more short of the plan, and in about half of that the
# command was under the limit. The wheel hardly moves there (EPS friction is about a third of the limit),
# e.g. 12-22 31--1774 s: 93 deg for 2.5 s at 0.88-0.95 with the plan asking 1.6 times as much. Causes:
# the turn rules ended at 5 m/s (18 km/h) while the turns are driven at 15-28, the NN's error slope is flat
# in a turn, and the learned offset was faded out even when it helped. So: the rules run to 30 km/h, the
# gains are higher, and the offset is dropped only while it holds against the turn.
# Closed-loop replay of both days through this code (logged plan and speed, wheel model fitted to the logs;
# the old code reproduces the logged shortfall within 4%): heading short of the plan 865 -> 781 and
# 499 -> 430 deg, time 15% short 163 -> 141 and 98 -> 79 s, 46 of 130 turns better and 1 worse (4 deg).
# Heading past the plan as the wheel unwinds goes up a little, 93 -> 116 and 89 -> 113 deg over all turns,
# 3.4 deg at most in one. The gain holds with the wheel model's speed, friction or stiffness 30% off.
# Turns that sit at the 3 Nm limit do not change; those need a lower speed.
# 2026-12-25: retuned KP 2 -> 1.25, KI 2 -> 6, KI_UNWIND 4 -> 2 on 213 turns of 12-21..24 with a wheel model refitted to them
# (R2 0.88 on days it did not see, 0.69 before). Compared with the plan of 0.3 s earlier, which is what the plan is made for
# (liveDelay). On the 65 turns not used for the choice: heading short of the plan 519 -> 501 deg (navigation turns -4.5%),
# time 15% short -5%, torque reversals -12%, past the plan +4.5 deg over all of them, no turn worse by more than 0.2 deg.
# Virtual turns with the plan redrawn from where the car is: 1% less wide (0.4-4% over four wheel models), 5% fewer reversals.
# What is left is the 3 Nm limit (54%) and the torque still ramping up (33%): a controller at full torque on any shortfall gains
# only 5-7%. Tried and dropped: more KP (wider once the plan reacts), torque from the plan 1 s ahead (the model sees only 27-40% of
# the coming change on the way in, so it gains nothing and cuts inside), 10% more feedforward. Not driven yet.

# Equinox custom (2026-12-22): steering friction compensation, in torque units (1.0 = the 3 Nm limit).
# The stock value is 0.05; the 12-22 rlogs (hands light, 8-25 m/s) fit 0.105-0.119 while the wheel moves.
# With too little of it the wheel holds as a bend ends, then lets go at once. Closed-loop replay of 96
# bend windows (12 s each): 0.05 -> 0.08 cuts the tracking error about 5% and adds about 6% torque activity.
# The replay does not reproduce the jolts themselves, so their change needs a drive. A first step on
# purpose: more than needed shakes the wheel on straights.
# A custom friction set in Advanced Lateral Tuning still replaces it (update_live_torque_params).
EQX_FRICTION = 0.08

class FluxModel:
  def __init__(self, params_file):
    with open(params_file, "r") as f:
      params = json.load(f)

    self.input_size = params["input_size"]

    self.input_mean = np.array(params["input_mean"], dtype=np.float32).T
    self.input_std = np.array(params["input_std"], dtype=np.float32).T

    self.layers = []
    for layer_params in params["layers"]:
      bias_array = np.array(layer_params[next(key for key in layer_params.keys() if key.endswith("_b"))], dtype=np.float32).T
      weight_array = np.array(layer_params[next(key for key in layer_params.keys() if key.endswith("_W"))], dtype=np.float32).T

      activation = layer_params["activation"]
      for name, replacement in ACTIVATION_FUNCTION_NAMES.items():
        activation = activation.replace(name, replacement)

      self.layers.append((weight_array, bias_array, activation))

    self.validate_layers()
    self.check_for_friction_override()

  # Begin activation functions.
  # These are called by name using the keys in the model json file
  @staticmethod
  def identity(x):
    return x

  @staticmethod
  def sigmoid(x):
    return 1 / (1 + np.exp(-x))
  # End activation functions

  def check_for_friction_override(self):
    self.friction_override = self.evaluate([[10.0, 0.0, 0.2]])[0] < 0.1

  def evaluate(self, input_arrays):
    padded_input_arrays = []
    for input_array in input_arrays:
      if len(input_array) != self.input_size:
        # If the input is length 2-4, then it's a simplified evaluation.
        # In that case, need to add on zeros to fill out the input array to match the correct length.
        if len(input_array) >= 2:
          input_array = input_array + [0] * (self.input_size - len(input_array))
        else:
          raise ValueError(f"Input length {len(input_array)} must be 2 or greater")

      padded_input_arrays.append(input_array)

    # Rescale the input array using the input_mean and input_std
    output = self.forward((np.array(padded_input_arrays, dtype=np.float32) - self.input_mean) / self.input_std)
    return output[:, 0].tolist()

  def forward(self, x):
    for weights, bias, activation in self.layers:
      x = getattr(self, activation)(x @ weights + bias)
    return x

  def validate_layers(self):
    for _, _, activation in self.layers:
      if not hasattr(self, activation):
        raise ValueError(f"Unknown activation function: {activation}")

def get_lookahead_value(future_values, current_value):
  if not future_values:
    return current_value

  if any(sign(value) != sign(current_value) for value in future_values):
    return 0.0

  return min(future_values + [current_value], key=abs)

def get_nn_model(car, eps_firmware) -> FluxModel | None:
  model_path = get_nn_model_path(car, eps_firmware)
  if model_path:
    model_name = os.path.splitext(os.path.basename(model_path))[0].split("_b'")[0]
    Params().put("NNFFModelName", model_name.replace("_", " "))
    return FluxModel(model_path)
  return None

def get_nn_model_path(car, eps_firmware) -> str | None:
  def best_model_path(query):
    candidates = frogpilot_utilities.get_nnff_model_files()
    if not candidates:
      return None, 0.0

    best = max(candidates, key=lambda model: similarity(model, query))
    return os.path.join(frogpilot_paths.NNFF_MODELS_PATH, f"{best}.json"), similarity(best, query)

  def find_valid_model(*queries_with_candidates):
    for query, candidate in queries_with_candidates:
      if query == candidate:
        if candidate in frogpilot_utilities.get_nnff_model_files():
          return os.path.join(frogpilot_paths.NNFF_MODELS_PATH, f"{candidate}.json")
      else:
        path, score = best_model_path(query)
        if path and candidate in path and score >= 0.9:
          return path
    return None

  substitutes = frogpilot_utilities.get_nnff_substitutes()
  sub_candidate = substitutes.get(car, car)

  candidates_to_check = [car]
  if car != sub_candidate:
    candidates_to_check.append(sub_candidate)

  queries = []
  for candidate in candidates_to_check:
    query_with_fw = f"{candidate} {eps_firmware}" if len(eps_firmware) > 3 else candidate
    queries.append((query_with_fw, candidate))
    queries.append((candidate, candidate))

  return find_valid_model(*queries)

def get_predicted_lateral_jerk(lat_accels, t_diffs):
  # compute finite difference between subsequent model_data.acceleration.y values
  # this is just two calls of np.diff followed by an element-wise division
  return (np.diff(lat_accels) / t_diffs).tolist()

# At a given roll, if pitch magnitude increases, the
# gravitational acceleration component starts pointing
# in the longitudinal direction, decreasing the lateral
# acceleration component. Here we do the same thing
# to the roll value itself, then passed to nnff.
def roll_pitch_adjust(roll, pitch):
  return roll * math.cos(pitch)

def sign(x):
  return 1.0 if x > 0 else -1.0 if x < 0 else 0.0

def similarity(s1: str, s2: str) -> float:
  return SequenceMatcher(None, s1, s2).ratio()

class LatControlNNFF(LatControl):
  def __init__(self, CP, CI, dt):
    super().__init__(CP, CI, dt)
    self.lat_torque_nn_model = get_nn_model(CP.carFingerprint, str(next((fw.fwVersion for fw in CP.carFw if fw.ecu == "eps"), "")).replace("\\", ""))
    self.nnff_loaded = self.lat_torque_nn_model is not None

    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.pid = PIDController(1.0, 0.3, 0.0, pos_limit=self.steer_max, neg_limit=-self.steer_max, rate=1/self.dt)
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg

    # Instantaneous lateral jerk changes very rapidly, making it not useful on its own,
    # however, we can "look ahead" to the future planned lateral jerk in order to gauge
    # whether the current desired lateral jerk will persist into the future, i.e.
    # whether it's "deliberate" or not. This lets us simply ignore short-lived jerk.
    # Note that LAT_PLAN_MIN_IDX is defined above and is used in order to prevent
    # using a "future" value that is actually planned to occur before the "current" desired
    # value, which is offset by the steerActuatorDelay.
    self.friction_look_ahead_bp = [9.0, 30.0]  # corresponding speeds in m/s in [0, ~40] in 1.0 increments
    self.friction_look_ahead_v = [1.4, 2.0]  # how many seconds in the future to look ahead in [0, ~2.1] in 0.1 increments

    # Scaling the lateral acceleration "friction response" could be helpful for some.
    # Increase for a stronger response, decrease for a weaker response.
    self.lat_accel_friction_factor = 0.7  # in [0, 3], in 0.05 increments. 3 is arbitrary safety limit
    self.lat_jerk_friction_factor = 0.4

    # precompute time differences between ModelConstants.T_IDXS
    self.t_diffs = np.diff(ModelConstants.T_IDXS)

    self.pitch = FirstOrderFilter(0.0, 0.5, 0.01)

    # NN model takes current v_ego, lateral_accel, lat accel/jerk error, roll, and past/future/planned data
    # of lat accel and roll
    # Past value is computed using previous desired lat accel and observed roll
    self.nn_friction_override = self.lat_torque_nn_model.friction_override if self.lat_torque_nn_model else False

    # setup future time offsets
    lat_delay = CP.steerActuatorDelay
    self.future_times = [0.3, 0.6, 1.0, 1.5]  # seconds in the future
    self.nn_future_times = [time + lat_delay for time in self.future_times]

    # setup past time offsets
    self.past_times = [-0.3, -0.2, -0.1]
    history_check_frames = [int(abs(time) * 100) for time in self.past_times]
    self.history_frame_offsets = [history_check_frames[0] - time for time in history_check_frames]
    self.lateral_accel_desired_deque = deque(maxlen=history_check_frames[0])
    self.past_future_len = len(self.past_times) + len(self.nn_future_times)
    self.roll_deque = deque(maxlen=history_check_frames[0])

    # Equinox custom (see EQX_*)
    self.equinox = str(CP.carFingerprint) in EQUINOX_FINGERPRINTS
    if self.equinox:
      self.torque_params.friction = EQX_FRICTION
    self.equinox_lat_accel_offset = 0.0
    self.equinox_turn_i_base = None  # integrator value before the current low-speed turn
    self.equinox_sway_filter = EquinoxSwayFilter(self.dt) if self.equinox else None

  def set_equinox_lat_accel_offset(self, offset, valid):
    """Equinox custom: the learned liveTorqueParameters.latAccelOffsetFiltered, 0 until it is valid."""
    self.equinox_lat_accel_offset = float(np.clip(offset, -EQX_LAT_OFFSET_MAX, EQX_LAT_OFFSET_MAX)) if valid else 0.0

  def equinox_adjust(self, ff, freeze_integrator, error, CS, steer_limited_by_safety, desired_curvature):
    """Equinox custom: stronger error response in a low-speed turn (see EQX_*). Returns ff, freeze_integrator, error."""
    turn_weight = 0.0
    if CS.vEgo >= EQX_TURN_MIN_SPEED:
      turn_weight = float(np.interp(abs(desired_curvature), [EQX_TURN_END_CURVATURE, EQX_TURN_MIN_CURVATURE], [0.0, 1.0]))
    # the learned straight-road offset is faded out through a low-speed turn, but only where it holds against it
    offset_ff = float(self.torque_from_lateral_accel(-self.equinox_lat_accel_offset, self.torque_params) -
                      self.torque_from_lateral_accel(0.0, self.torque_params))
    if offset_ff * desired_curvature < 0.0:
      offset_ff *= 1.0 - turn_weight * float(np.interp(CS.vEgo, [EQX_TURN_MAX_SPEED, EQX_TURN_FADE_SPEED], [1.0, 0.0]))
    ff += offset_ff

    turn_error = error
    hands_off_turn = turn_weight > 0.0 and CS.vEgo < EQX_TURN_MAX_SPEED and not CS.steeringPressed
    if hands_off_turn and error * desired_curvature > 0.0:
      turn_error = error * (1.0 + (EQX_TURN_KP - 1.0) * turn_weight)

    if hands_off_turn and turn_weight >= 1.0:
      if self.equinox_turn_i_base is None:
        self.equinox_turn_i_base = float(self.pid.i)
      # integrate here, with the PID's own anti-windup, and keep the PID's integrator frozen
      i_new = float(self.pid.i)
      if not steer_limited_by_safety:
        i_new += (EQX_TURN_KI if error * desired_curvature >= 0.0 else EQX_TURN_KI_UNWIND) * self.dt * float(error)
      # an integrator holding against the turn (the straight-road bias) is let go toward 0
      if i_new * desired_curvature < 0.0:
        step = EQX_TURN_RELEASE_PER_S * self.dt
        i_new = float(i_new + np.clip(-i_new, -step, step))
      p = float(self.pid.k_p) * float(turn_error)
      total = p + i_new + ff
      if total > self.pid.pos_limit:
        i_new = min(i_new, max(float(self.pid.i), self.pid.pos_limit - p - ff))
      elif total < self.pid.neg_limit:
        i_new = max(i_new, min(float(self.pid.i), self.pid.neg_limit - p - ff))
      self.pid.i = i_new
      freeze_integrator = True
    elif self.equinox_turn_i_base is not None and abs(desired_curvature) < EQX_TURN_END_CURVATURE:
      # the turn is over: ease the integrator back to its pre-turn value
      step = EQX_TURN_I_RETURN_PER_S * self.dt
      self.pid.i = float(self.pid.i + np.clip(self.equinox_turn_i_base - self.pid.i, -step, step))
      if abs(self.pid.i - self.equinox_turn_i_base) < 1e-3:
        self.equinox_turn_i_base = None
    return ff, freeze_integrator, turn_error

  def reset(self):
    super().reset()
    self.equinox_turn_i_base = None
    if self.equinox_sway_filter is not None:
      self.equinox_sway_filter.reset()
    self.lateral_accel_desired_deque.clear()
    self.roll_deque.clear()

  def update_live_delay(self, lat_delay):
    self.nn_future_times = [time + lat_delay for time in self.future_times]

  def update_live_torque_params(self, latAccelFactor, latAccelOffset, friction):
    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay, calibrated_pose, model_data, frogpilot_toggles):
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    if not active:
      output_torque = 0.0
      pid_log.active = False
    else:
      actual_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
      roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
      curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
      desired_lateral_accel = desired_curvature * CS.vEgo ** 2

      # desired rate is the desired rate of change in the setpoint, not the absolute desired curvature
      # desired_lateral_jerk = desired_curvature_rate * CS.vEgo ** 2
      actual_lateral_accel = actual_curvature * CS.vEgo ** 2
      lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

      low_speed_factor = np.interp(CS.vEgo, LOW_SPEED_X, LOW_SPEED_Y)**2
      setpoint = desired_lateral_accel + low_speed_factor * desired_curvature
      measurement = actual_lateral_accel + low_speed_factor * actual_curvature
      gravity_adjusted_lateral_accel = desired_lateral_accel - roll_compensation
      if self.nnff_loaded and frogpilot_toggles.nnff or frogpilot_toggles.nnff_lite:
        actual_curvature_rate = -VM.calc_curvature(math.radians(CS.steeringRateDeg), CS.vEgo, 0.0)
        actual_lateral_jerk = actual_curvature_rate * CS.vEgo ** 2
        lat_accel_friction_factor = self.lat_accel_friction_factor

        model_good = model_data is not None and len(model_data.orientation.x) >= CONTROL_N

        if model_good:
          # prepare "look-ahead" desired lateral jerk
          lookahead = np.interp(CS.vEgo, self.friction_look_ahead_bp, self.friction_look_ahead_v)
          friction_upper_idx = next((idxs for idxs, value in enumerate(ModelConstants.T_IDXS) if value > lookahead), 16)

          predicted_lateral_jerk = get_predicted_lateral_jerk(model_data.acceleration.y, self.t_diffs)
          desired_lateral_jerk = (np.interp(lat_delay, ModelConstants.T_IDXS, model_data.acceleration.y) - desired_lateral_accel) / lat_delay

          lookahead_lateral_jerk = get_lookahead_value(predicted_lateral_jerk[LAT_PLAN_MIN_IDX:friction_upper_idx], desired_lateral_jerk)

          if lookahead_lateral_jerk == 0.0:
            actual_lateral_jerk = 0.0
            lat_accel_friction_factor = 1.0

          lateral_jerk_setpoint = self.lat_jerk_friction_factor * lookahead_lateral_jerk
          lateral_jerk_measurement = self.lat_jerk_friction_factor * actual_lateral_jerk
        else:
          lateral_jerk_setpoint = 0
          lateral_jerk_measurement = 0
          lookahead_lateral_jerk = 0

        if self.nnff_loaded and model_good and frogpilot_toggles.nnff:
          # update past data
          pitch = 0
          roll = params.roll
          if calibrated_pose is not None:
            pitch = self.pitch.update(calibrated_pose.orientation.pitch)
            roll = roll_pitch_adjust(roll, pitch)

          self.roll_deque.append(roll)
          self.lateral_accel_desired_deque.append(desired_lateral_accel)

          # prepare past and future values
          # adjust future times to account for longitudinal acceleration
          adjusted_future_times = [time + 0.5 * CS.aEgo * (time / max(CS.vEgo, 1.0)) for time in self.nn_future_times]
          past_rolls = [self.roll_deque[min(len(self.roll_deque)-1, offset)] for offset in self.history_frame_offsets]
          future_rolls = [roll_pitch_adjust(np.interp(time, ModelConstants.T_IDXS, model_data.orientation.x) + roll, np.interp(time, ModelConstants.T_IDXS, model_data.orientation.y) + pitch) for time in adjusted_future_times]

          past_lateral_accels_desired = [self.lateral_accel_desired_deque[min(len(self.lateral_accel_desired_deque)-1, offset)] for offset in self.history_frame_offsets]
          future_lateral_accels = [np.interp(time, ModelConstants.T_IDXS, model_data.acceleration.y) for time in adjusted_future_times]

          base_input = [CS.vEgo, roll]
          nnff_common = past_rolls + future_rolls

          # compute NNFF error response
          nnff_setpoint_input = base_input[:1] + [setpoint, lateral_jerk_setpoint] + base_input[1:] + [setpoint] * self.past_future_len + nnff_common
          nnff_measurement_input = base_input[:1] + [measurement, lateral_jerk_measurement] + base_input[1:] + [measurement] * self.past_future_len + nnff_common

          # compute feedforward (same as nn setpoint output)
          error = setpoint - measurement
          friction_input = lat_accel_friction_factor * error + self.lat_jerk_friction_factor * lookahead_lateral_jerk
          nn_input = [CS.vEgo, desired_lateral_accel, friction_input, roll] + past_lateral_accels_desired + future_lateral_accels + nnff_common

          nn_inputs = [nnff_setpoint_input, nnff_measurement_input, nn_input]

          error_blend = np.interp(abs(desired_lateral_accel), [1.0, 2.0], [0.0, 1.0])
          if error_blend > 0.0:
            nn_inputs.append([CS.vEgo, error, lateral_jerk_setpoint - lateral_jerk_measurement, 0.0])

          nn_outputs = self.lat_torque_nn_model.evaluate(nn_inputs)
          torque_from_setpoint, torque_from_measurement, ff = nn_outputs[:3]

          pid_log.error = torque_from_setpoint - torque_from_measurement

          if error_blend > 0.0:  # blend in stronger error response when in high lat accel
            torque_from_error = nn_outputs[3]
            if sign(pid_log.error) == sign(torque_from_error) and abs(pid_log.error) < abs(torque_from_error):
              pid_log.error = float(pid_log.error * (1.0 - error_blend) + torque_from_error * error_blend)

          # apply friction override for cars with low NN friction response
          if self.nn_friction_override:
            friction_override = get_friction(friction_input, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)
            pid_log.error += float(self.torque_from_lateral_accel(friction_override, self.torque_params))
        else:
          torque_from_measurement = self.torque_from_lateral_accel(measurement, self.torque_params)
          torque_from_setpoint = self.torque_from_lateral_accel(setpoint, self.torque_params)

          pid_log.error = float(torque_from_setpoint - torque_from_measurement)

          error = desired_lateral_accel - actual_lateral_accel
          friction_input = lat_accel_friction_factor * error + self.lat_jerk_friction_factor * lookahead_lateral_jerk
          friction_compensation = (
            get_friction(friction_input, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)
            if frogpilot_toggles.nnff_lite else 0.0
          )
          ff = self.torque_from_lateral_accel(gravity_adjusted_lateral_accel + friction_compensation, self.torque_params)
      else:
        torque_from_measurement = self.torque_from_lateral_accel(measurement, self.torque_params)
        torque_from_setpoint = self.torque_from_lateral_accel(setpoint, self.torque_params)

        pid_log.error = float(torque_from_setpoint - torque_from_measurement)

        friction_compensation = get_friction(desired_lateral_accel - actual_lateral_accel, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)
        ff = self.torque_from_lateral_accel(gravity_adjusted_lateral_accel + friction_compensation, self.torque_params)

      freeze_integrator = steer_limited_by_safety or CS.steeringPressed or CS.vEgo < 5
      if self.equinox:
        ff, freeze_integrator, pid_log.error = self.equinox_adjust(ff, freeze_integrator, pid_log.error, CS,
                                                                   steer_limited_by_safety, desired_curvature)
      output_torque = self.pid.update(pid_log.error,
                                      feedforward=ff,
                                      speed=CS.vEgo,
                                      freeze_integrator=freeze_integrator)
      saturated = self.steer_max - abs(output_torque) < 1e-3
      if self.equinox_sway_filter is not None:
        output_torque = float(np.clip(self.equinox_sway_filter.update(output_torque, CS.vEgo), -self.steer_max, self.steer_max))

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque)
      pid_log.actualLateralAccel = float(actual_lateral_accel)
      pid_log.desiredLateralAccel = float(desired_lateral_accel)
      pid_log.saturated = bool(self._check_saturation(saturated, CS, steer_limited_by_safety, curvature_limited))

    # TODO left is positive in this convention
    return -output_torque, 0.0, pid_log
