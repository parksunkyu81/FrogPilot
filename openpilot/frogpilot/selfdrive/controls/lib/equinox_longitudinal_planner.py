"""Equinox custom: what the comma-pedal Equinox adds to openpilot's plan, once per planner frame (20 Hz).

  equinox_pedal_level    the acceleration ceiling (LOW / MID / HIGH / AUTO) and how fast the pedal may rise
  equinox_launch         the launch assist: a shorter gap and a pedal floor while the car ahead pulls away, the start from a stop
  equinox_engine_brake   the pedal eased when the driver is likely to brake soon
  equinox_brake_places   where the driver braked on the drives before, a cue for it
  equinox_follow_gap     the following time: a band per speed and driving profile, with a learned width
  equinox_catch_up       a quicker plan while the car ahead pulls away
  equinox_soft_return    no strong pull right after the driver lets go of the brake
  equinox_free_accel     ... and less acceleration on a free road while a brake is likely
  equinox_free_road      the pedal level, not the driving model, says how hard the car speeds up on a free road
  equinox_atc            slower before a navigation turn, and what the driver is told about it
  equinox_speed_limiter  ... and before speed cameras, in section enforcement, and at speed bumps

It lowers the plan's acceleration ceiling and cruise speed and sets its following time and jerk factor. The rest goes out as equinoxPlan: card
hands it to the GM carcontroller, controlsd keeps the integrator from winding up under the engine braking ceiling.

On equinox-custom this was spread over FrogPilot's planner process, which ran on the longitudinalPlan of the frame before. That is kept:
the plan's target, source and collision warning read here are those of the frame before.
"""
import math
import time
from types import SimpleNamespace

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.gm.values import CAR as GM, GMFlags
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_safe_obstacle_distance, get_stopped_equivalence_factor
from openpilot.selfdrive.modeld.constants import ModelConstants

from openpilot.frogpilot.selfdrive.controls.lib import equinox_brake_places
from openpilot.frogpilot.selfdrive.controls.lib.equinox_atc import EquinoxAtc
from openpilot.frogpilot.selfdrive.controls.lib.equinox_catch_up import OpeningLeadSmoothing
from openpilot.frogpilot.selfdrive.controls.lib.equinox_coast_learner import PARAM_KEY as COAST_PARAM, EquinoxCoastLearner
from openpilot.frogpilot.selfdrive.controls.lib.equinox_engine_brake import EquinoxEngineBrake
from openpilot.frogpilot.selfdrive.controls.lib.equinox_follow_gap import PARAM_KEY as FOLLOW_PARAM, EquinoxFollowGap
from openpilot.frogpilot.selfdrive.controls.lib.equinox_free_accel import EquinoxFreeAccel, STATE as FREE_ACCEL
from openpilot.frogpilot.selfdrive.controls.lib.equinox_free_road import EquinoxFreeRoad
from openpilot.frogpilot.selfdrive.controls.lib.equinox_green_light import LOOKAHEAD_S, EquinoxGreenLight
from openpilot.frogpilot.selfdrive.controls.lib.equinox_launch import EquinoxLaunch, EquinoxLeadDepart, launch_tr, model_lead_accel, model_lead_prob, \
                                                                          model_plan_speed
from openpilot.frogpilot.selfdrive.controls.lib.equinox_pedal_level import LEVEL_IDS, EquinoxPedalLevel
from openpilot.frogpilot.selfdrive.controls.lib.equinox_soft_return import IDLE, MODEL_T_S as SOFT_RETURN_T_S, EquinoxSoftReturn
from openpilot.frogpilot.selfdrive.controls.lib.equinox_speed_limiter import BUMP_LOG_PATH, CAM_DECEL_AUTO, EquinoxSpeedLimiter

GearShifter = car.CarState.GearShifter

NON_DRIVING_GEARS = (GearShifter.neutral, GearShifter.park, GearShifter.reverse, GearShifter.unknown)
PLAN_SOURCES = {v: k for k, v in log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants.items()}

# until the settings arrive
DEFAULT_TOGGLES = SimpleNamespace(equinox_pedal_level=1, equinox_launch_boost=False, equinox_standstill_launch=False, equinox_engine_brake=0,
                                  equinox_brake_places=equinox_brake_places.OFF, equinox_soft_return=False, equinox_atc=0, equinox_camera=False,
                                  equinox_cam_decel_rate=CAM_DECEL_AUTO, equinox_lane_change=False, equinox_turn_memory=0, equinox_turn_desire=False,
                                  green_light_alert=False, lead_departing_alert=False)

NAVI_TIMEOUT_S = 0.5                # equinoxNavi comes at 10 Hz

# ---- the red light veto (FrogPilot 0.9.7's conditional experimental mode) ----
STOP_TIME = 8.0
STOPPING_TIMES = [0.5, 1.5]
STOPPING_SPEED = 1.0                # m/s, planned speeds below this count as the model coming to a stop
SLOWDOWN_PERCENTAGE = 0.70
SLOWDOWN_RELEASE_PERCENTAGE = 0.75
THRESHOLD = 1 - 1 / math.e          # the condition has to hold for about the filter's time
CRUISING_SPEED = 5.                 # m/s
LEAD_STOP_MARGIN = 4.               # m past the planned stopping point where a lead still counts
MAX_T_FOLLOW = 3.0


def is_lead_relevant(lead, standstill, v_ego, model_length):
  following_speed = max(v_ego, CRUISING_SPEED)
  lead_speed = lead.vLead + min(lead.aLeadK, 0.) * ModelConstants.T_IDXS[-1] / 2

  relevant = lead.present
  relevant &= lead.dRel < (0. if standstill else model_length) + STOP_DISTANCE + LEAD_STOP_MARGIN
  relevant &= lead.dRel < STOP_DISTANCE + following_speed * MAX_T_FOLLOW + max(following_speed - lead_speed, 0.) * ModelConstants.T_IDXS[-1]
  return relevant


class StopLight:
  def __init__(self):
    self.filter = FirstOrderFilter(0., 1.5, DT_MDL)
    self.detected = False
    self.prev_standstill = False

  def update(self, v_ego, standstill, model_v2, lead):
    if self.prev_standstill and not standstill:
      self.filter.x = 0.
    self.prev_standstill = standstill

    times, speeds = np.array(model_v2.velocity.t), np.array(model_v2.velocity.x)
    if len(times) == 0 or len(times) != len(speeds) or len(model_v2.position.x) == 0:
      return self.detected

    upcoming = np.append(speeds[times < STOP_TIME], np.interp(STOP_TIME, times, speeds))
    slowing = upcoming.min() <= (SLOWDOWN_RELEASE_PERCENTAGE if self.detected else SLOWDOWN_PERCENTAGE) * v_ego
    stopping = np.interp(STOPPING_TIMES, times, speeds).max() < STOPPING_SPEED

    self.filter.update(bool((slowing or stopping) and not is_lead_relevant(lead, standstill, v_ego, model_v2.position.x[-1])))
    self.detected = self.filter.x >= THRESHOLD
    return self.detected


def on_motorway(sm, now):
  """The phone (TmapNDA, equinox_nda.py) says so, and it is linked."""
  navi = sm["equinoxNavi"]
  return bool(0. < sm.recv_time["equinoxNavi"] and now - sm.recv_time["equinoxNavi"] <= NAVI_TIMEOUT_S and navi.active > 0 and navi.isHighway)


class EquinoxLongitudinalPlanner:
  @staticmethod
  def is_for(CP):
    return CP.carFingerprint == GM.CHEVROLET_EQUINOX_CC and bool(CP.flags & GMFlags.PEDAL_LONG)

  @staticmethod
  def launch_source(candidates):
    """The plan the launch assist goes by. candidates: (acceleration, source, should stop) of each.

    openpilot 1.0 always takes the lowest of the lead, cruise, and driving model (e2e) plans; on equinox-custom the model's only counted in
    experimental mode. The model often speeds up a little less than the lead plan: taken as it is, that refused the launch floor in about
    half of the frames that had it on the drives of 2027-01-01. So the model's plan only counts here when it does not want to speed up."""
    if any(source == log.LongitudinalPlan.LongitudinalPlanSource.e2e and (accel <= 0. or should_stop) for accel, source, should_stop in candidates):
      return log.LongitudinalPlan.LongitudinalPlanSource.e2e
    return min((c for c in candidates if c[1] != log.LongitudinalPlan.LongitudinalPlanSource.e2e), key=lambda c: c[0])[1]

  def __init__(self, log_files=True):
    params = Params()

    self.pedal_level = EquinoxPedalLevel(log=log_files)
    self.coast = EquinoxCoastLearner(params.get(COAST_PARAM), params.put, log=log_files)
    self.follow = EquinoxFollowGap(params.get(FOLLOW_PARAM), params.put, log=log_files)
    self.opening_lead = OpeningLeadSmoothing()
    self.launch = EquinoxLaunch()
    self.launch.shadow.log_enabled = log_files
    self.stop_light = StopLight()
    # A failure turns engine braking off for the drive (no pedal ceiling)
    try:
      self.engine_brake = EquinoxEngineBrake(log=log_files)
    except Exception:
      cloudlog.exception("equinox_engine_brake: not loaded")
      self.engine_brake = None
    try:
      self.free_accel = EquinoxFreeAccel()
    except Exception:
      cloudlog.exception("equinox_free_accel: not loaded")
      self.free_accel = None
    self.soft_return = EquinoxSoftReturn()
    self.free_road = EquinoxFreeRoad()
    self.gps_service = get_gps_location_service(params)
    # Of no use without engine braking
    self.brake_places = equinox_brake_places.BrakePlaces().start() if log_files and self.engine_brake is not None else None

    self.atc = EquinoxAtc()
    self.speed = EquinoxSpeedLimiter(BUMP_LOG_PATH if log_files else "")

    self.soft_return_state = IDLE
    self.lead = (0., 0.)   # distance and relative speed, 0 with no lead
    self.desired_gap = 0.  # m, 0 with no lead
    self.green_light, self.lead_depart = EquinoxGreenLight(), EquinoxLeadDepart()
    self.told_green, self.told_departed = False, False

  def update(self, sm, toggles, plan, *, a_target, source, fcw, v_cruise):
    """plan: this frame's FrogPilotLongitudinalPlanner, whose max_acceleration, t_follow, jerk_factor, and v_cruise are changed.
    a_target, source (launch_source), fcw: of the plan made on the frame before."""
    toggles = SimpleNamespace(**{**vars(DEFAULT_TOGGLES), **vars(toggles)}) if toggles is not None else DEFAULT_TOGGLES
    now = time.monotonic()
    lead = sm["radarState"].leadOne
    self.lead = (float(lead.dRel), float(lead.vRel)) if lead.present else (0., 0.)
    v_ego = max(sm["carState"].vEgo, 0.)
    lat_accel = v_ego ** 2 * sm["controlsState"].curvature if sm.all_checks(["carState", "controlsState"]) else 0.

    v_cruise = plan.v_cruise = self.update_navigation(now, v_ego, sm, toggles, v_cruise)

    plan.max_acceleration = min(plan.max_acceleration, self.update_pedal_level(now, v_ego, lat_accel, sm, toggles, a_target))
    self.soft_return_state = IDLE
    if toggles.equinox_soft_return:
      plan.max_acceleration = self.update_soft_return(now, v_ego, sm, a_target, plan.max_acceleration)

    red_light = self.stop_light.update(v_ego, sm["carState"].standstill, sm["modelV2"], lead)
    launch = self.update_launch(v_ego, sm, toggles, PLAN_SOURCES.get(int(source), ""), fcw, v_cruise, red_light)
    self.update_standing(v_ego, sm, toggles, red_light)
    plan.t_follow = launch_tr(self.update_follow(now, v_ego, lat_accel, sm), launch)
    plan.jerk_factor *= self.update_opening_lead(v_ego, sm, plan.t_follow)
    self.desired_gap = float(get_safe_obstacle_distance(v_ego, plan.t_follow) - get_stopped_equivalence_factor(lead.vLead)) if lead.present else 0.

    self.update_coast(now, v_ego, lat_accel, sm)
    if self.brake_places is not None and self.engine_brake is not None:
      try:
        self.update_brake_places(now, v_ego, sm, toggles)
      except Exception:
        cloudlog.exception("equinox_brake_places: disabled")
        self.brake_places = None
    if self.engine_brake is not None:
      try:
        self.update_engine_brake(now, v_ego, sm, toggles, a_target)
      except Exception:
        cloudlog.exception("equinox_engine_brake: disabled")
        self.engine_brake = None

  def update_navigation(self, now, v_ego, sm, toggles, v_cruise):
    """The cruise speed, lower where a navigation turn, a camera, a section, or a speed bump asks for it. The caps are speeds of the
    cluster, which shows a little more than the real one. A failure ends all of them for the drive and leaves the driver's own speed."""
    if self.atc is None:
      return v_cruise
    try:
      navi = sm["equinoxNavi"]
      v_ego_diff = max(sm["carState"].vEgoCluster, v_ego) - v_ego
      self.atc.update(sm, now, v_ego, v_ego_diff, sm["carControl"].longActive, toggles)
      turning = self.atc.cap_kph > 0.
      self.speed.update(sm, now, v_ego, v_ego_diff, toggles, self.atc.cap_kph, float(navi.atcTargetSpeed) if turning else 0.,
                        float(navi.atcTargetDist) if turning else 0., self.coast)
      self.atc.finish_slowdown(self.speed.atc_applied)
      return v_cruise if self.speed.target is None else min(v_cruise, self.speed.target)
    except Exception:
      cloudlog.exception("equinox navigation: disabled")
      self.atc = self.speed = None
      return v_cruise

  def pedal_eased(self, now):
    """openpilot holds back by itself, or did a moment ago: the driver's gas then says nothing about the pedal level or the gap."""
    return any(part is not None and part.eased_recently(now) for part in (self.engine_brake, self.soft_return, self.free_accel))

  def update_pedal_level(self, now, v_ego, lat_accel, sm, toggles, a_target):
    CS, CC, lead = sm["carState"], sm["carControl"], sm["radarState"].leadOne
    return self.pedal_level.update(DT_MDL, toggles.equinox_pedal_level, v_ego, CS.gasPressed, CS.brakePressed, CC.enabled, CC.longActive,
                                   0. if self.pedal_eased(now) else a_target, lead.present, lead.vRel, lat_accel,
                                   sm["modelV2"].meta.laneChangeState != log.LaneChangeState.off, highway=on_motorway(sm, now))

  def update_soft_return(self, now, v_ego, sm, a_target, ceiling):
    """Both only lower the acceleration ceiling. A failure ends that part for the drive and leaves the ceiling."""
    CS, CC, speeds, lead = sm["carState"], sm["carControl"], sm["modelV2"].velocity, sm["radarState"].leadOne
    active = CC.longActive and all(sm.alive[s] and sm.valid[s] for s in ("carState", "carControl", "radarState"))
    lead_distance = lead.dRel if lead.present else 0.
    if self.soft_return is not None:
      try:
        known = len(speeds.t) > 0 and len(speeds.t) == len(speeds.x)
        ceiling = self.soft_return.update(now, DT_MDL, active, v_ego, CS.brakePressed, CS.gasPressed, lead_distance,
                                          float(np.interp(SOFT_RETURN_T_S, speeds.t, speeds.x)) if known else None, a_target, ceiling)
        self.soft_return_state = self.soft_return.state
      except Exception:
        cloudlog.exception("equinox_soft_return: disabled")
        self.soft_return = None
    if self.free_accel is not None:
      try:
        # the inputs are those of the frame before: engine braking comes later
        ceiling = self.free_accel.update(now, DT_MDL, active, v_ego, CS.brakePressed, CS.gasPressed, lead_distance,
                                         self.engine_brake.inputs if self.engine_brake is not None else None, a_target, ceiling)
        if self.free_accel.easing and self.soft_return_state == IDLE:
          self.soft_return_state = FREE_ACCEL
      except Exception:
        cloudlog.exception("equinox_free_accel: disabled")
        self.free_accel = None
    return ceiling

  def update_free_road(self, sm, active, model_accel, e2e_accel, cruise_accel):
    """The driving model's plan, raised to the cruise plan's while it clearly wants to speed up on a free road. After update(), in the planner's
    choice of the lowest plan. A failure ends it for the drive and leaves the model's."""
    if self.free_road is None:
      return e2e_accel
    try:
      CS, lead = sm["carState"], sm["radarState"].leadOne
      v_ego = max(CS.vEgo, 0.)
      active = active and sm["carControl"].longActive and not CS.gasPressed and not CS.brakePressed and \
               sm.all_checks(["carState", "carControl", "radarState", "controlsState", "modelV2"])
      return self.free_road.update(active, v_ego, v_ego ** 2 * sm["controlsState"].curvature, lead.present, lead.dRel, lead.vRel,
                                   self.stop_light.detected, model_accel, sm["modelV2"].action.shouldStop, e2e_accel, cruise_accel)
    except Exception:
      cloudlog.exception("equinox_free_road: disabled")
      self.free_road = None
      return e2e_accel

  def update_follow(self, now, v_ego, lat_accel, sm):
    CS, CC, lead = sm["carState"], sm["carControl"], sm["radarState"].leadOne
    return self.follow.update(DT_MDL, v_ego, sm["selfdriveState"].personality, lead.present, lead.dRel, lead.vLead, lead.aLeadK, CC.longActive,
                              CS.gasPressed, CS.brakePressed, CC.actuators.accel, lat_accel,
                              sm["modelV2"].meta.laneChangeState != log.LaneChangeState.off, self.pedal_eased(now))

  def update_opening_lead(self, v_ego, sm, t_follow):
    """The factor for the plan's costs of a change in acceleration: lower while the car ahead pulls away."""
    lead, leads = sm["radarState"].leadOne, sm["modelV2"].leadsV3
    gap_over_target = lead_speed_change = 0.
    active = bool(sm["carControl"].longActive and lead.present and sm.valid["modelV2"] and len(leads))
    if active:
      wanted = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(lead.vLead)
      gap_over_target = (lead.dRel - wanted) / max(v_ego, 1.)
      speeds = leads[0].v
      lead_speed_change = speeds[1] - speeds[0] if len(speeds) > 1 else 0.
    return self.opening_lead.update(DT_MDL, active, v_ego, lead.vLead, gap_over_target, lead_speed_change)

  def update_launch(self, v_ego, sm, toggles, source, fcw, v_cruise, red_light):
    """Returns how far the following time goes toward the launch's."""
    CS, CC, lead, model = sm["carState"], sm["carControl"], sm["radarState"].leadOne, sm["modelV2"]
    radar_errors = sm["radarState"].radarErrors
    model_valid = sm.valid["modelV2"]
    return self.launch.update(
      DT_MDL, bool(toggles.equinox_launch_boost), cruise_enabled=CC.enabled, long_active=CC.longActive, v_ego=v_ego, a_ego=CS.aEgo,
      gas_pressed=CS.gasPressed, brake_pressed=CS.brakePressed, lead_status=lead.present, lead_distance=lead.dRel, lead_v_lead=lead.vLead,
      model_lead_accel=model_lead_accel(model) if model_valid else 0., can_valid=CS.canValid, radar_valid=sm.valid["radarState"],
      radar_error=bool(radar_errors.canError or radar_errors.radarUnavailableTemporary), fcw=bool(fcw), plan_valid=sm.all_checks(),
      plan_source=source, curve_active=False, curve_target=float("inf"),  # 1.0 slows for curves in the e2e plan, which the source rules out
      speed_limit_target=v_cruise if v_cruise > 0. else float("inf"), standstill_mode=bool(toggles.equinox_standstill_launch),
      model_plan_speed=model_plan_speed(model, ModelConstants.T_IDXS) if model_valid else float("nan"),
      lead_prob=model_lead_prob(model) if model_valid else 0.,
      vetoes={
        "red_light": red_light,
        "model_stop": model.action.shouldStop,
        "parking_brake": CS.parkingBrake,
        "gear": CS.gearShifter in NON_DRIVING_GEARS,
        "main_paused": sm["equinoxCarState"].equinoxMainPaused,
      })

  def update_standing(self, v_ego, sm, toggles, red_light):
    """The voices for a car that stands: the light is green, the car ahead has left."""
    CS, lead, model = sm["carState"], sm["radarState"].leadOne, sm["modelV2"]
    driving_gear = CS.gearShifter not in NON_DRIVING_GEARS
    times, speeds = model.velocity.t, model.velocity.x
    valid = len(times) > 0 and len(times) == len(speeds) and len(model.position.x) > 0
    planned = float(np.interp(LOOKAHEAD_S, times, speeds)) if valid else 0.
    waiting = CS.standstill and driving_gear and not (valid and is_lead_relevant(lead, CS.standstill, v_ego, model.position.x[-1]))
    green = self.green_light.update(DT_MDL, waiting, planned, CS.leftBlinker or CS.rightBlinker, red_light)
    departed = self.lead_depart.update(DT_MDL, v_ego, lead.present, lead.modelProb, lead.dRel, lead.vLead, CS.gasPressed,
                                       self.launch.standstill_go or self.launch.shadow.would_go)
    self.told_green = green and toggles.green_light_alert
    self.told_departed = departed and toggles.lead_departing_alert and driving_gear

  def update_coast(self, now, v_ego, lat_accel, sm):
    """How hard the car coasts with the pedal at zero, one cue of engine braking. No grade known: nothing learned."""
    orientation = sm["carControl"].orientationNED
    if sm.alive["carOutput"] and sm.valid["carOutput"] and len(orientation) == 3:
      CS = sm["carState"]
      self.coast.update(now, DT_MDL, v_ego, CS.aEgo, sm["carOutput"].actuatorsOutput.gas, CS.gasPressed, CS.brakePressed,
                        sm["carControl"].longActive, lat_accel, orientation[1])

  def update_brake_places(self, now, v_ego, sm, toggles):
    CS, eb = sm["carState"], self.engine_brake
    self.brake_places.update(now, time.time(), toggles.equinox_brake_places, v_ego, CS.brakePressed, CS.gasPressed,
                             equinox_brake_places.read_gps(sm, self.gps_service), cue=eb.place_cue,
                             eased=eb.place_leads and sm["equinoxCarState"].equinoxEbHolding, prob=eb.prob, ready=eb.place_open)

  def update_engine_brake(self, now, v_ego, sm, toggles, a_target):
    CS, CC, model, radar = sm["carState"], sm["carControl"], sm["modelV2"], sm["radarState"]
    predictions, orientation, leads = model.meta.disengagePredictions, CC.orientationNED, model.leadsV3
    # modelV2 paces this process; the others must not be left over from a stalled process
    fresh = all(sm.alive[s] and sm.valid[s] for s in ("carState", "carControl", "radarState"))
    leads_v3 = None
    if len(leads) > 1 and len(leads[0].v) > 2 and len(leads[0].a) > 0:
      leads_v3 = (leads[0].prob, leads[0].v[0], leads[0].a[0], leads[0].v[1], leads[0].v[2])
    lead_one, lead_two = ((lead.present, lead.dRel, lead.vRel, lead.aLeadK) for lead in (radar.leadOne, radar.leadTwo))
    self.engine_brake.update(
      now, DT_MDL, toggles.equinox_engine_brake, CC.longActive and fresh and CS.gearShifter == GearShifter.drive,
      v_ego, CS.aEgo, CS.gasPressed, CS.brakePressed, orientation[1] if len(orientation) == 3 else None, a_target, lead_one, lead_two,
      leads_v3, list(model.velocity.t), list(model.velocity.x), model.action.desiredAcceleration, list(predictions.brakeDisengageProbs),
      list(predictions.gasDisengageProbs), list(predictions.brake3MetersPerSecondSquaredProbs), sm["carOutput"].actuatorsOutput.gas,
      self.coast.coast_decel, held=sm["equinoxCarState"].equinoxEbHolding,
      place=self.brake_places.strength if self.brake_places is not None else 0., use_place=toggles.equinox_brake_places == equinox_brake_places.ON)

  def publish(self, sm, pm):
    msg = messaging.new_message("equinoxPlan")
    msg.valid = sm.all_checks()
    plan = msg.equinoxPlan

    plan.equinoxPedalLevel = LEVEL_IDS[self.pedal_level.level]
    plan.equinoxPedalAuto = self.pedal_level.is_auto
    plan.equinoxPedalRiseScale = float(self.pedal_level.rise_scale)
    plan.equinoxLeadDistance, plan.equinoxLeadVRel = self.lead
    plan.equinoxDesiredGap = self.desired_gap

    plan.equinoxFollowGapScale = float(self.follow.gap_scale)
    plan.equinoxFollowPhase = self.follow.phase_id
    plan.equinoxSoftReturn = self.soft_return_state
    if self.brake_places is not None:
      plan.equinoxBrakePlace = self.brake_places.hud

    plan.equinoxLaunchActive = bool(self.launch.active)
    plan.equinoxLaunchFloor = float(self.launch.floor_accel)
    plan.equinoxLaunchBoostFactor = float(self.launch.boost_factor)
    plan.equinoxLaunchCap = float(self.launch.accel_cap)
    plan.equinoxLaunchState = self.launch.detector.state
    plan.equinoxStandstillGoRaw = bool(self.launch.shadow.would_go_raw)
    plan.equinoxStandstillGo = bool(self.launch.standstill_go)
    plan.equinoxRedLight = bool(self.stop_light.detected)
    plan.equinoxGreenLight = bool(self.told_green)
    plan.equinoxLeadDeparted = bool(self.told_departed)

    if self.engine_brake is not None:
      plan.equinoxEbStrength = float(self.engine_brake.strength)
      plan.equinoxEbProb = float(self.engine_brake.prob)
      plan.equinoxEbDepth = float(self.engine_brake.depth)
      plan.equinoxEbActive = bool(self.engine_brake.active)

    if self.atc is not None:
      self.atc.fill(plan)
      self.speed.fill(plan)

    pm.send("equinoxPlan", msg)
