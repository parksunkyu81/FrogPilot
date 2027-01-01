#!/usr/bin/env python3
import math
import time
from numbers import Number

from cereal import car, custom, log
import cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.frogpilot.common import frogpilot_utilities, frogpilot_variables
from openpilot.frogpilot.controls.lib.equinox_atc import navi_fresh
from openpilot.frogpilot.controls.lib.equinox_catch_up import PedalFeedforward
from openpilot.frogpilot.controls.lib.equinox_desire import TURN_MEMORY_ALONE, turn_start_m
from openpilot.frogpilot.controls.lib.equinox_lane_centre import EquinoxLaneCentre
from openpilot.frogpilot.controls.lib.equinox_pedal_resume import EquinoxCeilingRelease, EquinoxPedalResume, EquinoxResponseWait, pedal_is_empty
from openpilot.frogpilot.controls.lib.equinox_steer_cutoff import EquinoxSteerCutoff
from openpilot.frogpilot.controls.lib.equinox_turn_help import (EquinoxPathHelp, EquinoxPushHelp, EquinoxTurnHelp, EquinoxTurnOppositeLimit, held_curvature,
                                                                  path_curvature, plan_floor, signal_turn_dir, turn_dir_from_desire, turn_is_done, turn_is_far)
from openpilot.frogpilot.controls.lib.neural_network_feedforward import LatControlNNFF

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)

    # FrogPilot variables
    self.FPCP = messaging.log_from_bytes(self.params.get("FrogPilotCarParams", block=True), custom.FrogPilotCarParams)

    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.FPCP)

    self.sm = messaging.SubMaster(['liveDelay', 'liveParameters', 'liveTorqueParameters', 'modelV2', 'selfdriveState',
                                   'liveCalibration', 'livePose', 'longitudinalPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'], poll='selfdriveState')
    self.equinox_lane_centre = None
    if self.CP.carFingerprint == "CHEVROLET_EQUINOX_CC" and self.CP.lateralTuning.which() == "torque":
      # Equinox custom: slowly to the middle of the lane (equinox_lane_centre.py)
      self.equinox_lane_centre = EquinoxLaneCentre()
      self.pm = messaging.PubMaster(['carControl', 'controlsState', 'equinoxLaneCentre'])
    else:
      self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    # Equinox custom: no integrator windup while the comma pedal comes back after a driver press
    self.equinox_pedal_resume = None
    if self.CP.carFingerprint == "CHEVROLET_EQUINOX_CC" and self.CP.enableGasInterceptorDEPRECATED:
      self.equinox_pedal_resume = EquinoxPedalResume()
      self.equinox_ceiling_release = EquinoxCeilingRelease()
      self.LoC.equinox_feedforward = PedalFeedforward()
      self.LoC.equinox_response = EquinoxResponseWait()
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

    # FrogPilot variables
    self.sm = self.sm.extend(['frogpilotCarState', 'frogpilotPlan', 'frogpilotProcessState'])

    self.frogpilot_toggles = frogpilot_variables.get_frogpilot_toggles()
    self.lat_smooth_seconds = frogpilot_utilities.get_model_lat_smooth_seconds(self.frogpilot_toggles.model)
    self.using_custom_torque_params = False

    if self.CP.lateralTuning.which() == "torque" and (self.frogpilot_toggles.nnff or self.frogpilot_toggles.nnff_lite):
      self.LaC = LatControlNNFF(self.CP, self.CI, DT_CTRL)

    # Equinox custom: steering off slightly before minSteerSpeed while slowing (equinox_steer_cutoff.py)
    self.equinox_steer_cutoff = None
    if self.CP.carFingerprint == "CHEVROLET_EQUINOX_CC":
      self.equinox_steer_cutoff = EquinoxSteerCutoff(self.CP.minSteerSpeed)

    # Equinox custom: 0.8.14's help floor through a navigation turn (equinox_turn_help.py)
    self.equinox_turn_help = None
    if self.CP.carFingerprint == "CHEVROLET_EQUINOX_CC" and self.CP.lateralTuning.which() == "torque":
      self.equinox_turn_help = EquinoxTurnHelp()
      self.equinox_turn_limit = EquinoxTurnOppositeLimit()
      self.equinox_path_help = EquinoxPathHelp()
      self.equinox_push_help = EquinoxPushHelp()
      self.sm = self.sm.extend(['equinoxNavi', 'frogpilotModelV2'])

    if hasattr(self.LaC, "pid"):
      self.base_k_p = self.LaC.pid._k_p

  def update(self):
    self.sm.update(15)
    if self.sm.updated["liveCalibration"]:
      self.pose_calibrator.feed_live_calib(self.sm['liveCalibration'])
    if self.sm.updated["livePose"]:
      device_pose = Pose.from_live_pose(self.sm['livePose'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_pose)

    # FrogPilot variables
    if hasattr(self.LaC, "pid") and self.CP.lateralTuning.which() != "pid":
      self.LaC.pid._k_p = [self.base_k_p[0], [k_p * self.frogpilot_toggles.steerKp for k_p in self.base_k_p[1]]]

    if self.sm.updated['liveDelay'] and hasattr(self.LaC, "update_live_delay"):
      self.LaC.update_live_delay(self.sm['liveDelay'].lateralDelay)

    self.frogpilot_toggles = frogpilot_variables.get_frogpilot_toggles(self.sm)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['liveParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['liveTorqueParameters']
      if self.sm.all_checks(['liveTorqueParameters']) and \
         ((torque_params.useParams and not self.frogpilot_toggles.force_auto_tune_off) or self.frogpilot_toggles.force_auto_tune):
        self.LaC.update_live_torque_params(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

        # FrogPilot variables
        self.using_custom_torque_params = True
      elif (not torque_params.useParams and self.using_custom_torque_params and not self.frogpilot_toggles.force_auto_tune) or \
           self.frogpilot_toggles.use_custom_friction or self.frogpilot_toggles.use_custom_latAccelFactor:
        self.LaC.update_live_torque_params(self.frogpilot_toggles.latAccelFactor, self.CP.lateralTuning.torque.latAccelOffset, self.frogpilot_toggles.friction)
        self.using_custom_torque_params = self.frogpilot_toggles.use_custom_friction or self.frogpilot_toggles.use_custom_latAccelFactor
      # Equinox custom: NNFF gets the learned lat accel offset even with useParams off (neural_network_feedforward.py EQX_*)
      if hasattr(self.LaC, "set_equinox_lat_accel_offset"):
        self.LaC.set_equinox_lat_accel_offset(torque_params.latAccelOffsetFiltered,
                                              self.sm.all_checks(['liveTorqueParameters']) and torque_params.liveValid)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill

    # Equinox custom
    if self.equinox_steer_cutoff is not None:
      standstill |= self.equinox_steer_cutoff.update(CS.vEgo, CS.aEgo)

    # FrogPilot variables
    force_decel = bool((self.sm["driverMonitoringState"].awarenessStatus < 0.) or
                       (self.sm["selfdriveState"].state == State.softDisabling))
    lateral_allowed = not self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL or self.sm["frogpilotCarState"].alwaysOnLateralAllowed
    lateral_active = (lateral_allowed and self.sm["selfdriveState"].active) or self.sm["frogpilotCarState"].alwaysOnLateralEnabled

    CC.latActive = lateral_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill) and self.sm['frogpilotPlan'].lateralCheck
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    (force_decel or not self.sm['frogpilotCarState'].pauseLongitudinal) and self.CP.openpilotLongitudinalControl

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)

    # FrogPilot variables
    pid_accel_limits = (pid_accel_limits[0], min(pid_accel_limits[1], self.frogpilot_toggles.max_desired_acceleration))

    # Equinox custom
    equinox_no_windup = False
    equinox_pedal_empty = False
    if self.equinox_pedal_resume is not None:
      pitch = float(self.calibrated_pose.orientation.xyz[1]) if self.calibrated_pose is not None else 0.
      pedal_request = float(self.CI.CC.calc_pedal_command(self.LoC.last_output_accel, CS.vEgo, True))
      pedal_sent = self.sm['carOutput'].actuatorsOutput.gas
      equinox_no_windup = self.equinox_pedal_resume.update(CC.longActive, CS.vEgo, pedal_sent, pedal_request, DT_CTRL)
      # engine braking (equinox_engine_brake.py): the pedal ceiling is not the controller's doing, so nothing builds up under it
      # or while the pedal comes back afterwards
      ceiling_holds = False
      fpp = self.sm['frogpilotPlan']
      if fpp.equinoxEbActive and self.sm.alive['frogpilotPlan'] and CC.longActive:
        ceiling_holds = self.CI.CC.equinox_engine_brake_holds(self.LoC.last_output_accel, CS.vEgo, pitch,
                                                              fpp.equinoxEbStrength, fpp.equinoxEbDepth)
      equinox_no_windup |= self.equinox_ceiling_release.update(CC.longActive, ceiling_holds, pedal_sent, pedal_request, DT_CTRL)
      # with the pedal already empty the integrator has nothing left to take off
      equinox_pedal_empty = pedal_is_empty(lambda accel: self.CI.CC.equinox_slope_pedal(accel, CS.vEgo, pitch), self.LoC.pid.i,
                                           long_plan.aTarget, self.CP.longitudinalTuning.kfDEPRECATED, CS.vEgo)

    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits, self.frogpilot_toggles,
                                            equinox_no_windup, equinox_pedal_empty))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    # Equinox custom: no curvature away from the turn while a turn desire is out, except to straighten the car
    # before the turn can begin, and a gradual release after a cancel (equinox_turn_help.py)
    if self.equinox_turn_help is not None:
      # the middle of the lane first, so that the turn's limits and clip_curvature below hold for the sum
      signal = CS.leftBlinker or CS.rightBlinker or model_v2.meta.laneChangeState != LaneChangeState.off or self.sm['frogpilotModelV2'].equinoxDesire != 0
      centre_curvature = self.equinox_lane_centre.update(self.frogpilot_toggles.equinox_lane_centre, self.frogpilot_toggles.equinox_lens_offset,
                                                         CC.latActive, CS.vEgo, CS.steeringPressed, signal, model_v2,
                                                         self.sm.updated['modelV2'], self.sm.alive['modelV2'])
      if CC.latActive:
        new_desired_curvature += centre_curvature
        fp_model, navi = self.sm['frogpilotModelV2'], self.sm['equinoxNavi']
        turn_dir = turn_dir_from_desire(fp_model.equinoxDesire)
        turn_side = 1 if turn_dir < 0.0 else 2
        alone = navi.turnMemoryStart == turn_side + TURN_MEMORY_ALONE
        known_m = navi.turnMemoryDist if alone or navi.turnMemoryStart == turn_side else None   # equinox_turn_memory.py
        far = (turn_dir != 0.0 and navi_fresh(self.sm, time.monotonic()) and
               turn_is_far(str(navi.atcType), navi.xDistToTurn, turn_start_m(CS.vEgo, right=turn_dir > 0.0), turn_dir, known_m, alone))
        new_desired_curvature = self.equinox_turn_limit.update(new_desired_curvature, CS.vEgo, turn_dir, far,
                                                               str(fp_model.equinoxTurnEndReason) == "cancel", fp_model.equinoxTurnLatched != 0)
      else:
        self.equinox_turn_limit.reset()
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    lat_delay = self.sm["liveDelay"].lateralDelay + self.lat_smooth_seconds

    actuators.curvature = self.desired_curvature
    steer, steeringAngleDeg, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.desired_curvature,
                                                       curvature_limited, lat_delay,
                                                       self.calibrated_pose,
                                                       self.sm['modelV2'],
                                                       self.frogpilot_toggles)
    # Equinox custom: a driver turning the wheel toward the turn desire is never pushed back, and the
    # command keeps at least the plan's feedforward toward the turn (0.8.14 5018b475), and as far as the
    # driver pushes also the model path's (equinox_turn_help.py, EquinoxPathHelp)
    if self.equinox_turn_help is not None:
      if CC.latActive:
        turn_dir = turn_dir_from_desire(self.sm['frogpilotModelV2'].equinoxDesire)
        # before the turn desire: the blinker on a near navigation turn's side and a push that way
        signal_dir = 0.0
        if self.sm['frogpilotModelV2'].equinoxTurnAutoReady and navi_fresh(self.sm, time.monotonic()):
          navi = self.sm['equinoxNavi']
          signal_dir = signal_turn_dir(str(navi.atcType), navi.xDistToTurn)
        turn_done = turn_is_done(self.sm['frogpilotModelV2'].equinoxTurnLatched, str(self.sm['frogpilotModelV2'].equinoxTurnEndReason))
        help_dir = self.equinox_turn_help.update(CS.vEgo, CS.steeringTorque, turn_dir, signal_dir, turn_done)
        floor = 0.0
        if not self.equinox_turn_help.signal_only:
          floor = plan_floor(help_dir, self.desired_curvature, CS.vEgo, lp.roll, self.LaC.torque_from_lateral_accel,
                             self.LaC.torque_params, self.LaC.steer_max)
          path_floor = 0.0
          if help_dir != 0.0 and self.sm['frogpilotModelV2'].equinoxTurnLatched != 0:
            path = path_curvature(model_v2.orientation.z, model_v2.orientationRate.z, model_v2.velocity.x, CS.vEgo, lat_delay)
            path_floor = plan_floor(help_dir, held_curvature(help_dir, path, self.curvature), CS.vEgo, lp.roll,
                                    self.LaC.torque_from_lateral_accel, self.LaC.torque_params, self.LaC.steer_max)
          floor = self.equinox_path_help.update(help_dir, CS.steeringTorque, floor, path_floor, self.LaC.steer_max)
        else:
          self.equinox_path_help.reset()
        steer = EquinoxTurnHelp.apply(steer, help_dir, floor)
        # the blinker and a push toward it, with or without navigation: up to the full command (EquinoxPushHelp)
        steer = EquinoxTurnHelp.apply(steer, *self.equinox_push_help.update(CS.vEgo, CS.steeringTorque, CS.steeringAngleDeg, self.curvature,
                                                                            CS.leftBlinker, CS.rightBlinker, turn_dir, self.LaC.steer_max,
                                                                            self.sm['carOutput'].actuatorsOutput.torque))
      else:
        self.equinox_turn_help.reset()
        self.equinox_path_help.reset()
        self.equinox_push_help.reset()
    actuators.torque = float(steer)
    actuators.steeringAngleDeg = float(steeringAngleDeg)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    # FrogPilot variables
    CC.cruiseControl.resume &= not self.sm['frogpilotPlan'].forcingStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active or self.sm['frogpilotCarState'].alwaysOnLateralEnabled:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool((self.sm['driverMonitoringState'].awarenessStatus < 0.) or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # Equinox custom
    if self.equinox_lane_centre is not None and self.sm.updated['modelV2']:
      centre_send = messaging.new_message('equinoxLaneCentre')
      centre_send.valid = self.sm.valid['modelV2']
      centre_send.equinoxLaneCentre.state = self.equinox_lane_centre.state
      centre_send.equinoxLaneCentre.offset = float(self.equinox_lane_centre.offset)
      centre_send.equinoxLaneCentre.learned = float(self.equinox_lane_centre.learned)
      centre_send.equinoxLaneCentre.accel = float(self.equinox_lane_centre.accel)
      self.pm.send('equinoxLaneCentre', centre_send)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
