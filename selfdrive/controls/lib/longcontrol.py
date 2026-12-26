import numpy as np
from cereal import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP, active, long_control_state, v_ego,
                             should_stop, brake_pressed, cruise_standstill, frogpilot_toggles=None):
  # FrogPilot variables
  cruise_standstill = cruise_standstill and not CP.enableGasInterceptorDEPRECATED

  stopping_condition = should_stop
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)
  started_condition = v_ego > (CP.vEgoStarting if frogpilot_toggles is None else frogpilot_toggles.vEgoStarting)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        if starting_condition and CP.startingState:
          long_control_state = LongCtrlState.starting
        else:
          long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition and CP.startingState:
        long_control_state = LongCtrlState.starting
      elif starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state in [LongCtrlState.starting, LongCtrlState.pid]:
      if stopping_condition:
        long_control_state = LongCtrlState.stopping
      elif started_condition:
        long_control_state = LongCtrlState.pid
  return long_control_state

class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController((CP.longitudinalTuning.kpBP, CP.longitudinalTuning.kpV),
                             (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0

    # Equinox custom: speed-matched pedal feedforward (equinox_catch_up.py), set by controlsd on that car only
    self.equinox_feedforward = None
    # Equinox custom: the integrator waits for the car's answer (equinox_pedal_resume.py), as above
    self.equinox_response = None

  def reset(self):
    self.pid.reset()
    if self.equinox_feedforward is not None:
      self.equinox_feedforward.reset()
    if self.equinox_response is not None:
      self.equinox_response.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits, frogpilot_toggles, equinox_no_windup=False,
             equinox_pedal_empty=False):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP, active, self.long_control_state, CS.vEgo,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill, frogpilot_toggles)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > frogpilot_toggles.stopAccel:
        output_accel = min(output_accel, 0.0)
        output_accel -= frogpilot_toggles.stoppingDecelRate * DT_CTRL
      self.reset()

    elif self.long_control_state == LongCtrlState.starting:
      output_accel = a_target if frogpilot_toggles.human_acceleration else frogpilot_toggles.startAccel
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      feedforward = a_target * (self.CP.longitudinalTuning.kfDEPRECATED or 1.0)
      if self.equinox_feedforward is not None:
        feedforward += self.equinox_feedforward.update(a_target, CS.vEgo, DT_CTRL)
      if self.equinox_response is not None:
        error = self.equinox_response.update(a_target, CS.aEgo, CS.vEgo, equinox_no_windup, DT_CTRL)
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=feedforward,
                                     # Equinox custom: see equinox_pedal_resume.py, False elsewhere
                                     freeze_integrator=(equinox_no_windup and error > 0.) or (equinox_pedal_empty and error < 0.))

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
