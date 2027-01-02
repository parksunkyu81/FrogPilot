"""Equinox custom: the 0.8.14 TmapNDA speed camera / section enforcement / speed bump slowdown (P2).

0.8.14 selfdrive/road_speed_limiter.py RoadSpeedLimiter.get_max_speed, ported to the FrogPilot
planner (equinox_longitudinal_planner.py, 20 Hz). It reads equinoxNavi (equinox_nda, which already applies
0.8.14's normalize_road_limit) and returns one cruise cap:
  - camera: 95% of the camera's limit (floored at 20 km/h), reached CAM_REACH_S before the
    camera along a constant-decel curve, started / held / released as 0.8.14 did;
  - section enforcement (구간단속): 95% of the section limit while inside, with the start-camera
    bridge until TmapNDA sends the section block;
  - speed bump: SpeedBumpPlanner (equinox_speed_bump.py, 0.8.14 as is), 20 km/h from 20 m out;
  - the AutoTurnControl cap (equinox_atc.py) joins here as in 0.8.14: the lowest cap wins, a
    winning ATC cap ends the camera slowdown, a winning bump ends both.
The caps are cluster speeds [km/h] as in 0.8.14; the planner takes them to its true speed the
way the speed limit controller does (cap - (vEgoCluster - vEgo)).

What differs (each marked "FrogPilot:"):
  - the camera slope is the "Speed Camera Slowdown Rate" setting: "Auto" (the default, 0.8.14's
    only behaviour) is 0.6 x the learned coast decel at 30-60 km/h clamped to 0.17-0.20 m/s^2
    (equinox_coast_learner.py, the planner's own copy, so no wait for its minute save), 0.17 before
    anything is learned; or a fixed 0.17-0.20;
  - equinoxNavi comes at 10 Hz and is dropped after ATC_MSG_TIMEOUT_S (0.5 s), 0.8.14 3 s;
  - the units are always km/h (0.8.14's is_metric branch: this car is metric).
"""
import json
import math
import os
import threading

from openpilot.common.constants import CV

from openpilot.frogpilot.selfdrive.controls.lib.equinox_atc import navi_fresh
from openpilot.frogpilot.selfdrive.controls.lib.equinox_auto_turn_control import auto_decel_rate
from openpilot.frogpilot.selfdrive.controls.lib.equinox_speed_bump import SPEED_BUMP_CAM_TYPE, SpeedBumpPlanner

# ── road_speed_limiter.py constants, as in 0.8.14 ────────────────────────────────────────────
CAMERA_SPEED_FACTOR = 0.95
CAMERA_TARGET_FLOOR = 20.
CAM_DECEL_MS2 = 0.17           # FrogPilot: the setting's default (0.8.14 before it had learned)
CAM_DECEL_LIMITS = (0.17, 0.20)
CAM_DECEL_AUTO_FACTOR = 0.6
CAM_DECEL_INTERVAL_S = 60.
CAM_DECEL_AUTO = 16            # FrogPilot: the setting's "Auto" step (0, 0.8.14's value, too)
CAM_REACH_S = 6.
CAM_START_MARGIN_KPH = 3.
CAM_RELEASE_MARGIN_KPH = 10.
CAM_HOLD_S = 10.

SECTION_START_CAM_TYPE = 2
SECTION_IN_CAM_TYPES = (3, 4)      # 구간단속 끝, 구간단속중
SECTION_BRIDGE_PASS_M = 150
SECTION_BRIDGE_S = 10.
SECTION_BRIDGE_LEFT_DIST_M = 1000

MIN_LIMIT_HIGHWAY = 40
MIN_LIMIT = 20
MAX_LIMIT = 120

# What holds the car, for equinoxPlan.equinoxSpeedSource (logs and analysis).
SOURCE_NONE, SOURCE_CAMERA, SOURCE_SECTION, SOURCE_BUMP, SOURCE_ATC = 0, 1, 2, 3, 4

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
BUMP_LOG_PATH = os.getenv("SPEED_BUMP_LOG_PATH", os.path.join(LOG_DIR, "speed_bump.jsonl"))
BUMP_LOG_INTERVAL_S = 0.5
BUMP_LOG_MAX_BYTES = 2 * 1024 * 1024


def cam_auto_decel(learn_json):
  """road_speed_limiter._update_cam_decel: 0.6 x the learned coast decel, inside CAM_DECEL_LIMITS."""
  try:
    return auto_decel_rate(learn_json, CAM_DECEL_AUTO_FACTOR, CAM_DECEL_LIMITS, CAM_DECEL_MS2)
  except Exception:
    return CAM_DECEL_MS2


def cam_decel_rate(setting, auto_rate=CAM_DECEL_MS2):
  """The "Speed Camera Slowdown Rate" setting [0.01 m/s^2] in m/s^2: a fixed 0.17-0.20, else
  (Auto, 0 or anything out of range) auto_rate."""
  try:
    rate = int(setting) / 100.
  except (TypeError, ValueError):
    return auto_rate
  if not CAM_DECEL_LIMITS[0] - 1e-6 <= rate <= CAM_DECEL_LIMITS[1] + 1e-6:
    return auto_rate
  return rate


class BumpLog:
  """0.8.14 road_speed_limiter.BumpLog as is: one line every 0.5 s while a bump is reported or
  tracked, and one at every planner event (detect / slow / pass / release / lost)."""

  def __init__(self, path=BUMP_LOG_PATH):
    self.path = path
    self.last_t = -1e9
    self.prev_phase = 'idle'

  def update(self, now, v_ego_ms, cam_type, cam_limit, cam_dist, bump_dist, target_kph, planner):
    tracking = bool(planner.tracking)
    phase = planner.phase
    events = list(planner.events)
    changed = bool(events) or phase != self.prev_phase
    self.prev_phase = phase
    relevant = phase != 'idle' or bump_dist is not None or cam_type == SPEED_BUMP_CAM_TYPE
    if not (changed or (relevant and now - self.last_t >= BUMP_LOG_INTERVAL_S)):
      return
    self.last_t = now
    since_passed = (round(planner.odo - planner.passed_pos, 1)
                    if planner.passed_pos is not None else None)
    line = json.dumps({
      't': round(now, 2), 'event': '+'.join(events) if events else 'tick',
      'phase': phase, 'bump_no': planner.bump_no,
      'kph': round(v_ego_ms * 3.6, 1),
      'cam_type': int(cam_type), 'cam_limit': int(cam_limit), 'cam_dist': int(cam_dist),
      'bump_dist': bump_dist, 'tracking': tracking,
      'recover_kph': None if planner.recover_kph is None else round(planner.recover_kph, 1),
      'est_dist': round(planner.est_dist, 1) if tracking else None,
      'target_kph': None if target_kph is None else round(target_kph, 1),
      'since_passed_m': since_passed,
      'candidate': None if planner.candidate is None else round(planner.candidate[0] - planner.odo, 1),
    }, separators=(',', ':'))
    path = self.path

    def write():
      try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if os.path.exists(path) and os.path.getsize(path) > BUMP_LOG_MAX_BYTES:
          os.replace(path, path + ".1")
        with open(path, 'a') as f:
          f.write(line + "\n")
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()


class EquinoxSpeedLimiter:
  """RoadSpeedLimiter.get_max_speed on equinoxNavi, once per model frame."""

  def __init__(self, bump_log_path=BUMP_LOG_PATH):
    self.slowing_down = False
    self.started_dist = 0
    self.section_start = None   # (limit, last distance, time) of the last start camera seen
    self.bump_planner = SpeedBumpPlanner()
    self.speed_bump_active = False
    self.bump_log = BumpLog(bump_log_path)
    self.cam_decel = CAM_DECEL_MS2
    self.cam_auto_decel = CAM_DECEL_MS2
    self.cam_auto_t = -1e9
    self.now = 0.
    self.reset_outputs()

  def reset_outputs(self):
    self.cap_kph = 0.          # the cap in force [km/h, cluster], 0 none
    self.target = None         # the cruise target [m/s] for the planner, None = no cap
    self.source = SOURCE_NONE
    self.limit_kph = 0         # the posted limit behind it (camera / section / bump 20)
    self.left_dist = 0.        # metres to that camera / section end / bump
    self.atc_applied = False   # the ATC cap is the one in force (its box and voice may show)

  def reset(self):
    self.slowing_down = False
    self.speed_bump_active = False
    self.section_start = None
    self.bump_planner.reset()
    self.reset_outputs()

  def update(self, sm, now, v_ego, v_ego_diff, frogpilot_toggles, atc_cap_kph=0., atc_target_kph=0., atc_dist=0.,
             coast_learner=None):
    """atc_cap_kph / atc_target_kph / atc_dist: EquinoxAtc's floored cap (0 none), its target and
    distance, as _atc_limit returned them. Without equinoxNavi only the ATC cap is left (none).
    coast_learner: the planner's EquinoxCoastLearner for the Auto camera slope (None: 0.17)."""
    self.now = now
    self.reset_outputs()
    camera_on = bool(getattr(frogpilot_toggles, "equinox_camera", False))
    if not navi_fresh(sm, now):
      # 0.8.14 recv(): a dead receiver's last camera or bump must not stay in force.
      self.reset()
      return
    # 0.8.14 re-read the learned slope once a minute.
    if now - self.cam_auto_t >= CAM_DECEL_INTERVAL_S:
      self.cam_auto_t = now
      self.cam_auto_decel = cam_auto_decel(coast_learner.to_json() if coast_learner is not None else None)
    self.cam_decel = cam_decel_rate(getattr(frogpilot_toggles, "equinox_cam_decel_rate", CAM_DECEL_AUTO), self.cam_auto_decel)
    navi = sm["equinoxNavi"]
    cluster_speed = max(0., (v_ego + v_ego_diff) * CV.MS_TO_KPH)

    cam_result = (0, 0, 0, SOURCE_NONE)
    bump_target_kph = None
    if camera_on:
      cam_result, bump_target_kph = self._camera_and_bump(navi, cluster_speed)
    else:
      self.slowing_down = False
      self.speed_bump_active = False
      self.section_start = None
      self.bump_planner.reset()

    # AutoTurnControl turn slowdown: the lower of it and the camera/section cap wins.
    if atc_cap_kph > 0 and (cam_result[0] <= 0 or atc_cap_kph < cam_result[0]):
      if self.slowing_down and cam_result[0] > 0:
        self.slowing_down = False   # camera hands over to ATC
      cam_result = (atc_cap_kph, atc_target_kph, atc_dist, SOURCE_ATC)
      self.atc_applied = True

    if self.speed_bump_active:
      # 방지턱이 아직 멀어 목표가 높을 때는 더 낮은 카메라·구간 제한이 이긴다.
      if not 0 < cam_result[0] < bump_target_kph:
        self.slowing_down = False
        self.atc_applied = False
        cam_result = (bump_target_kph, SpeedBumpPlanner.BUMP_SPEED_KPH, self.bump_planner.left_dist, SOURCE_BUMP)

    cap, limit, dist, source = cam_result
    if cap > 0:
      self.cap_kph = float(cap)
      self.limit_kph = int(round(limit))
      self.left_dist = float(dist)
      self.source = source
      # FrogPilot: the cluster cap taken to the planner's true speed, as SLC and ATC do.
      self.target = max(self.cap_kph * CV.KPH_TO_MS - v_ego_diff, 1.)

  def _camera_and_bump(self, navi, cluster_speed):
    """get_max_speed up to the ATC step: ((cap, limit, dist, source), bump target or None)."""
    is_highway = bool(navi.isHighway)
    cam_type = int(navi.camType)
    cam_left_dist = int(navi.camLimitSpeedLeftDist)
    cam_limit = int(navi.camLimitSpeed)
    section_limit = int(navi.sectionLimitSpeed)
    section_left_dist = int(navi.sectionLeftDist)
    min_limit = MIN_LIMIT_HIGHWAY if is_highway else MIN_LIMIT

    # 방지턱은 전용 플래너가 전담한다. 거리는 두 SDI 칸 중 어디서 왔든 bumpLeftDist로 온다.
    v_ego_ms = cluster_speed * CV.KPH_TO_MS
    bump_dist = int(navi.bumpLeftDist or 0)
    if bump_dist <= 0 and cam_type == SPEED_BUMP_CAM_TYPE:
      bump_dist = cam_left_dist   # bumpLeftDist를 모르는 송신자
    bump_dist = bump_dist if bump_dist > 0 else None
    bump_target_kph = self.bump_planner.update(
      SPEED_BUMP_CAM_TYPE if bump_dist is not None else 0, bump_dist, v_ego_ms, self.now)
    self.speed_bump_active = bump_target_kph is not None
    self.bump_log.update(self.now, v_ego_ms, cam_type, cam_limit, cam_left_dist,
                         bump_dist, bump_target_kph, self.bump_planner)

    if cam_type == SPEED_BUMP_CAM_TYPE:
      # 첫 칸이 방지턱 자체: 카메라 감속은 없다 (통과 직후 재보고·150m 고정값 포함)
      self.slowing_down = False
      return (0, cam_limit, cam_left_dist, SOURCE_NONE), bump_target_kph
    return self._camera_or_section_limit(cluster_speed, cam_type, cam_limit, cam_left_dist,
                                         section_limit, section_left_dist, min_limit), bump_target_kph

  @staticmethod
  def _camera_target(limit, factor=CAMERA_SPEED_FACTOR):
    """Camera / section target: limit x factor, floored at CAMERA_TARGET_FLOOR (never above the limit)."""
    return max(limit * factor, min(limit, CAMERA_TARGET_FLOOR))

  def _camera_cap(self, cluster_speed, cam_limit_speed, left_dist, in_section=False):
    """(speed ceiling [km/h], whether it applies now) for a camera left_dist m ahead."""
    target_clu = self._camera_target(cam_limit_speed)
    if in_section:
      # 구간단속 안: 곡선 없이 목표가 바로 상한.
      return target_clu, True
    vt = target_clu * CV.KPH_TO_MS
    d = float(left_dist) - vt * CAM_REACH_S
    cap_ms = math.sqrt(vt * vt + 2. * self.cam_decel * max(0., d))
    cap_clu = max(target_clu, cap_ms * CV.MS_TO_KPH)
    v_ms = max(0., float(cluster_speed)) * CV.KPH_TO_MS

    if cap_clu <= cluster_speed + CAM_START_MARGIN_KPH:
      active = True            # 지금 줄이기 시작해야 곡선을 지킨다
    elif float(left_dist) <= max(v_ms, vt) * CAM_HOLD_S:
      active = True            # 목표 이하로 달리는 중: 카메라 직전에만 목표를 상한으로
    elif self.slowing_down:
      active = cap_clu <= cluster_speed + CAM_RELEASE_MARGIN_KPH
    else:
      active = False
    return cap_clu, active

  def _camera_or_section_limit(self, cluster_speed, cam_type, cam_limit_speed, cam_limit_speed_left_dist,
                               section_limit_speed, section_left_dist, min_limit):
    """Camera / section-enforcement slowdown from the first SDI slot (bumps excluded)."""
    now = self.now
    has_cam = cam_limit_speed_left_dist > 0
    has_section = section_left_dist > 0
    if has_section or (has_cam and cam_type in SECTION_IN_CAM_TYPES):
      self.section_start = None
    elif has_cam and cam_type == SECTION_START_CAM_TYPE and min_limit <= cam_limit_speed <= MAX_LIMIT:
      self.section_start = (cam_limit_speed, cam_limit_speed_left_dist, now)

    def bridge():
      """The start camera's limit while the section data has not arrived yet, else None."""
      st = self.section_start
      if st is None:
        return None
      limit, last_dist, seen_t = st
      if last_dist > SECTION_BRIDGE_PASS_M or now - seen_t > SECTION_BRIDGE_S:
        if now - seen_t > SECTION_BRIDGE_S:
          self.section_start = None
        return None
      self.slowing_down = True
      return self._camera_target(limit), limit, SECTION_BRIDGE_LEFT_DIST_M, SOURCE_SECTION

    if has_cam:
      if min_limit <= cam_limit_speed <= MAX_LIMIT:
        in_section = section_left_dist >= 10
        cap_clu, active = self._camera_cap(cluster_speed, cam_limit_speed, cam_limit_speed_left_dist,
                                           in_section=in_section)
        if active:
          first_started = not self.slowing_down
          self.slowing_down = True
          self.started_dist = cam_limit_speed_left_dist if first_started else self.started_dist
          return cap_clu, cam_limit_speed, cam_limit_speed_left_dist, SOURCE_SECTION if in_section else SOURCE_CAMERA

      if cam_type != SECTION_START_CAM_TYPE:
        held = bridge()
        if held is not None:
          return held
      self.slowing_down = False
      return 0, cam_limit_speed, cam_limit_speed_left_dist, SOURCE_NONE

    elif has_section:
      if min_limit <= section_limit_speed <= MAX_LIMIT:
        self.slowing_down = True
        return self._camera_target(section_limit_speed), section_limit_speed, section_left_dist, SOURCE_SECTION
      self.slowing_down = False
      return 0, section_limit_speed, section_left_dist, SOURCE_NONE

    held = bridge()
    if held is not None:
      return held
    self.slowing_down = False
    return 0, 0, 0, SOURCE_NONE

  def fill(self, plan):
    """equinoxPlan equinoxSpeed* fields (logs, analysis)."""
    plan.equinoxSpeedCapKph = float(self.cap_kph)
    plan.equinoxSpeedSource = int(self.source)
    plan.equinoxSpeedLimitKph = int(self.limit_kph)
    plan.equinoxSpeedLeftDist = float(self.left_dist)
