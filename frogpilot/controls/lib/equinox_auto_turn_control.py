# Equinox custom: a verbatim copy of the 0.8.14 selfdrive/controls/lib/auto_turn_control.py.
# Until the auto turn control is ported (P2) equinox_nda runs it in mode 0 (off) only for the
# turn guidance it parses from TmapNDA: xTurnInfo and the distance to the turn counted down by vEgo.
"""AutoTurnControl (ATC): navigation-driven lane changes, turns and turn slowdown.

Ported from carrotpilot (ajouatom/openpilot, branch carrot-wip, commit
77dd33357a73, 2026-11-21), openpilot/selfdrive/carrot/carrot_serv.py:
  - TURN_TYPE_MAPPING    <- CarrotServ._update_tbt() turn_type_mapping
  - update_tbt()         <- the GuidePoint block of CarrotServ.update() + _update_tbt()
  - update()             <- the TBT part of CarrotServ.update_navi()
  - _update_auto_turn()  <- CarrotServ.update_auto_turn()
  - calculate_current_speed() <- CarrotServ.calculate_current_speed()
The decisions (thresholds, distances, mapping, pause rule, mode switch) are
carrot's, unchanged. What differs is only the plumbing:
  - Input is TmapNda's 'apilot' object, which arrives on UDP 2843 inside the
    road_limit packet road_speed_limiter.py already receives. It is the same
    JSON TmapNda sends carrotpilot on UDP 7706 (nTBTDist, nTBTTurnType, ...).
  - Distance between packets is counted down from vEgo * dt (carrot uses
    selfdriveState.distanceTraveled, which 0.8.14 does not have).
  - A stale link (no packet for STALE_S) clears the turn, like carrot's
    active_carrot <= 1 reset.
  - The map/road screen switch (AutoTurnMapChange) is not ported: EON has no
    map screen.
"""
import math


# carrot_serv.py _update_tbt(): nTBTTurnType -> (navType, navModifier, xTurnInfo)
# xTurnInfo: 1 left turn, 2 right turn, 3 left fork/ramp, 4 right fork/ramp,
#            5 rotary, 6 tollgate, 7 u-turn, 8 arrive, 0 notification
TURN_TYPE_MAPPING = {
  12: ("turn", "left", 1),
  16: ("turn", "sharp left", 1),
  13: ("turn", "right", 2),
  19: ("turn", "sharp right", 2),
  102: ("off ramp", "slight left", 3),
  105: ("off ramp", "slight left", 3),
  112: ("off ramp", "slight left", 3),
  115: ("off ramp", "slight left", 3),
  101: ("off ramp", "slight right", 4),
  104: ("off ramp", "slight right", 4),
  111: ("off ramp", "slight right", 4),
  114: ("off ramp", "slight right", 4),
  7: ("fork", "left", 3),
  44: ("fork", "left", 3),
  17: ("fork", "left", 3),
  75: ("fork", "left", 3),
  76: ("fork", "left", 3),
  118: ("fork", "left", 3),
  6: ("fork", "right", 4),
  43: ("fork", "right", 4),
  73: ("fork", "right", 4),
  74: ("fork", "right", 4),
  123: ("fork", "right", 4),
  124: ("fork", "right", 4),
  117: ("fork", "right", 4),
  131: ("rotary", "slight right", 5),
  132: ("rotary", "slight right", 5),
  140: ("rotary", "slight left", 5),
  141: ("rotary", "slight left", 5),
  133: ("rotary", "right", 5),
  134: ("rotary", "sharp right", 5),
  135: ("rotary", "sharp right", 5),
  136: ("rotary", "sharp left", 5),
  137: ("rotary", "sharp left", 5),
  138: ("rotary", "sharp left", 5),
  139: ("rotary", "left", 5),
  142: ("rotary", "straight", 5),
  14: ("turn", "uturn", 7),
  201: ("arrive", "straight", 8),
  51: ("notification", "straight", 0),
  52: ("notification", "straight", 0),
  53: ("notification", "straight", 0),
  54: ("notification", "straight", 0),
  55: ("notification", "straight", 0),
  153: ("", "", 6),  # TG
  154: ("", "", 6),  # TG
  249: ("", "", 6),  # TG
}

# carrot_settings.json / params_keys.h defaults
DEFAULT_MODE = 0            # AutoTurnControl: 0 off, 1 lane/turn, 2 lane/turn + speed, 3 speed
DEFAULT_SPEED_TURN = 15     # AutoTurnControlSpeedTurn [km/h] (carrot: 20)
DEFAULT_TURN_END = 6        # AutoTurnControlTurnEnd [s]
# AutoNaviSpeedDecelRate [0.01 m/s^2]. carrot's default is 120 (1.2 m/s^2), set
# for cars that brake. This car slows by coasting only: the learned coast decel
# is 0.17-0.20 m/s^2 at 50-60 km/h (road_speed_limiter.py CAM_DECEL_MS2), so a
# 1.2 curve starts far too late and the car reaches the turn fast. 20 = 0.20.
DEFAULT_DECEL_RATE = 20
# AutoNaviSpeedDecelRate 0 = 자동: the slope follows how this car really coasts,
# from follow_learner's learned coast decel (CommaFollowLearn), averaged over
# the 30-60 km/h bins where turns are approached, times AUTO_DECEL_FACTOR.
# 12-01/12-02 drives (5100 s of foot-off coasting): median 0.28-0.38 m/s^2 at
# 30-60 km/h, the learned bins 0.27-0.41. At the fixed 0.10 a 60 km/h approach
# started 1.08 km out; the driver pressed the gas 51 times on 5 turns with the
# car held at the cap (35-42 km/h), median 170 m before the turn point.
# A slope near the real coast starts the slowdown where letting go of the
# pedal brings the car to the target anyway (60 km/h: ~430 m, 50: ~270 m).
# The factor stays under 1 so a weaker coast (gentle downhill) still arrives
# close to the target; the car cannot brake, so steeper than the coast only
# means arriving faster.
#
# FrogPilot: 0.85 -> 0.55 (2026-12-23), together with taking the road grade out of the learner. The learned
# mean is now the coast on the level (0.45-0.49 over 30-60 km/h), and 0.85 of that is the 0.35 limit on every
# drive: too late, as many roads here fall towards the turn. 1468 virtual turns to 15 km/h on the grades of
# the 12-21/22/23 drives, from 60 km/h, still over 25 km/h 12.5 m before the turn: slope 0.21 12 %, 0.25 16 %,
# 0.30 22 %, 0.35 28 %; time against 0.21: -4.1, -7.5, -10.0 s. The old slope wandered between 0.18 and 0.35,
# median 0.31 (device log, 245 records). 0.55 keeps it near 0.25, the fallback below.
AUTO_DECEL_FACTOR = 0.55
AUTO_DECEL_BAND_KPH = (30., 60.)
AUTO_DECEL_LIMITS = (0.15, 0.35)
AUTO_DECEL_FALLBACK = 0.25   # no learned state yet
# Intersection turns (left and right) slow to AutoTurnControlSpeedTurn, the
# "회전 목표 속도" setting; 0 = no slowdown. The default is 15: a 90-degree
# corner of ~10 m radius needs ~250-300 deg of wheel, and at the 300 torque cap
# openpilot alone reaches ~260 deg only at 11-15 km/h (~170 deg at 20-25).
# Settings under this are raised to it: LKAS drops out below 10 km/h, so a
# lower target would leave the car unsteered mid-turn.
TURN_SPEED_MIN_KPH = 15
# The navigation's turn point is about the middle of the intersection, and the
# cap used to end there, so the car sped up while still turning and lost wheel.
# The turn cap is held for this many metres past the point -- the rest of the
# corner and the exit. Counted from the car's own travel, because the
# navigation moves on to the next instruction once the point is passed.
TURN_HOLD_M = 20.
# The hold arms only on the final approach to a turn.
TURN_ARM_M = 30.
# Equinox custom (2026-12-25): the hold ends as soon as the car is through the corner: turned TURN_OUT_HEADING_DEG towards
# the turn since the hold armed, and the wheel back under TURN_OUT_WHEEL_DEG. By distance alone the cap stayed on a straight
# exit road for a median of 3 s, and the driver pressed the gas in most of those (12-21..24 drives, tuning-log.md). A turn
# that bends less than that keeps the full distance. Heading is integrated from the wheel angle as in equinox_desire.py
# (TURN_LATCH_*; carState.yawRate reads 0 on this car). Tighter than its "done" (45 / 45 deg): this one lets the car speed up.
TURN_OUT_HEADING_DEG = 50.
TURN_OUT_WHEEL_DEG = 30.
TURN_OUT_WHEELBASE = 2.72
TURN_OUT_STEER_RATIO = 16.8
# The navigation distance can go from -3 back to +1 m at the turn point. That armed the same turn a second time with its
# heading back at 0, so the cap stayed on for the full distance (22 of 69 turns, 12-23..25 drives). A turn armed this close
# to its point, this soon after the last one the same way, is the same turn and keeps the heading turned so far.
TURN_SAME_DIST_M = 10.
TURN_SAME_TRAVEL_M = 40.

# Equinox custom (2026-12-30): a right fork took the road limit as its target whatever its bend. 00000064 2458 s: a fork on a
# 50 km/h road taken at 55 km/h, the steering at its limit for 2 s and the curvature at 0.0092 of the 0.0108 1/m asked. The
# 1.4 m/s^2 the steering holds to the right (equinox_corner.py) is about 41 km/h there. 43 is 50 less 14 %, one step at most.
# Roads limited to more than 50 keep the limit (their ramps are not measured), and so do left forks.
RIGHT_FORK_SLOW_ROAD_KPH = 50
RIGHT_FORK_MAX_KPH = 43
# Equinox custom (2026-12-30): the lowest road limit seen over the last FORK_HOLD_M to a fork stays its target. 00000064 2526 s:
# the target went from 30 to 50 km/h 76 m before a left fork, the cap from 36 to 53, and the car sped up from 30 to 39 km/h into
# a bend of 25 m radius; the steering was then at its limit for 5 s and the car ran wide. Only while the limit is
# RIGHT_FORK_SLOW_ROAD_KPH or less: on a faster road a wrong low value for a few seconds would slow the car all the way to the
# fork. The 30 used when the phone knows no limit is not held.
FORK_HOLD_M = 200.
FORK_HOLD_JUMP_M = 30.      # the distance going up by more than this is another fork (on that one it went from 81 to 96 m)

NO_LIMIT_KPH = 250.
ATC_SAFE_SEC = 2.0          # update_auto_turn(): safe_sec = 2.0
STALE_S = 6.                # road_speed_limiter.py drops road_limit after 6 s
# Distance resync from the phone. Every packet used to overwrite the countdown
# with nTBTDist. TmapNda keeps re-sending its last guidance when TMAP stops
# updating it (2026-11-26 drives: "18 m, turn left" for 67 s at 12-36 km/h,
# "107 m, turn right" for ~140 s), so the turn sat 18 m ahead for a minute,
# held the turn stage and its speed cap. And the phone's distance runs 1-2 m
# behind the car's, so around the turn-stage edge (~44 m) every packet pushed
# the countdown back over it: 49 turn <-> atc flips within 3 s on 11-23..26.
# Now a packet moves the countdown only when the phone's value changes, and
# not upward by up to RESYNC_LAG_M on the same instruction.
RESYNC_LAG_M = 15.


def calculate_current_speed(left_dist, safe_speed_kph, safe_time, safe_decel_rate):
  """carrot_serv.py CarrotServ.calculate_current_speed(), unchanged."""
  safe_speed = safe_speed_kph / 3.6
  safe_dist = safe_speed * safe_time
  decel_dist = left_dist - safe_dist

  if decel_dist <= 0:
    return safe_speed_kph

  # v_i^2 = v_f^2 + 2ad
  temp = safe_speed**2 + 2 * safe_decel_rate * decel_dist

  if temp < 0:
    speed_mps = safe_speed
  else:
    speed_mps = math.sqrt(temp)
  return max(safe_speed_kph, min(250, speed_mps * 3.6))


def auto_decel_rate(learn_json, factor=AUTO_DECEL_FACTOR, limits=AUTO_DECEL_LIMITS,
                    fallback=AUTO_DECEL_FALLBACK):
  """Slowdown slope [m/s^2] from the CommaFollowLearn param (str/bytes/None):
  factor x the learned coast decel over AUTO_DECEL_BAND_KPH, clipped to limits.

  Bins with too few samples use follow_accel_cap's default coast curve;
  with none learned at all, fallback. Also used for the camera curve
  (road_speed_limiter.CAM_DECEL_*), with its own factor and limits.
  """
  # FrogPilot: the coast learner is equinox_coast_learner.py (EquinoxCoastLearn, the same format).
  from openpilot.frogpilot.controls.lib.equinox_coast_learner import COAST_BINS_KPH, default_coast_curve, read_coast_curve
  if not learn_json:
    return fallback
  curve = read_coast_curve(learn_json)
  if curve == default_coast_curve():
    return fallback   # nothing learned yet; the default curve is a guess
  vals = [m for b, m in zip(COAST_BINS_KPH, curve)
          if AUTO_DECEL_BAND_KPH[0] <= b <= AUTO_DECEL_BAND_KPH[1] and math.isfinite(m)]
  if not vals:
    return fallback
  rate = factor * sum(vals) / len(vals)
  return min(max(rate, limits[0]), limits[1])


def _interp(x, xp, fp):
  """np.interp for a scalar on a short table; np.interp costs ~44 us on the EON."""
  if x <= xp[0]:
    return float(fp[0])
  for i in range(1, len(xp)):
    if x <= xp[i]:
      return fp[i - 1] + (fp[i] - fp[i - 1]) * (x - xp[i - 1]) / (xp[i] - xp[i - 1])
  return float(fp[-1])


def _int(v, default):
  try:
    return int(v)
  except (TypeError, ValueError):
    return default


# A push against a fork instruction cancels it ("... canceled", for the rest of
# that fork) only once held this long (2026-12-08, on request). carrot cancelled
# on a single frame of steeringPressed: of 6 fork cancels (2026-11-22..12-07)
# two were 0.1-0.2 s touches (11-27--23-42-50 641 s at 149 m, 12-07--09-03-23
# 480 s at 152 m); the deliberate ones were held 0.7-1.2 s.
FORK_CANCEL_PRESS_S = 0.5


class AutoTurnControl:
  def __init__(self):
    # GuidePoint (carrot_serv.py __init__ defaults)
    self.nRoadLimitSpeed = 30
    self.nRoadLimitSpeed_counter = 0
    self.road_limit_known = False    # nRoadLimitSpeed came from the phone, not the 30 for "no limit known"
    self.nTBTDist = 0
    self.nTBTTurnType = -1
    self.nTBTNextRoadWidth = 0
    self.nTBTDistNext = 0
    self.nTBTTurnTypeNext = -1

    self.navType, self.navModifier, self.xTurnInfo = "invalid", "", -1
    self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = "invalid", "", -1
    self.xDistToTurn = 0.
    self.xDistToTurnNext = 0.
    self._tbt_key = None        # (nTBTTurnType, nTBTDist) of the last packet
    self._tbt_next_key = None   # (nTBTTurnTypeNext, nTBTDistNext)

    self.atc_paused = False
    self.atc_activate_count = 0
    self.now = 0.
    self.cancel_press_t0 = None   # when the push against the fork began (FORK_CANCEL_PRESS_S)

    # params
    self.autoTurnControl = DEFAULT_MODE
    self.autoTurnControlSpeedTurn = DEFAULT_SPEED_TURN
    self.autoTurnControlTurnEnd = DEFAULT_TURN_END
    self.autoNaviSpeedDecelRate = DEFAULT_DECEL_RATE * 0.01

    self.last_packet_t = -1e9

    # outputs
    self.atcType = "none"
    self.atcSpeed = 0.
    self.atcDist = 0.
    self.atcSpeedNext = 0.
    self.atcDistNext = 0.
    self.atc_desired = NO_LIMIT_KPH       # after the mode switch
    self.atc_desired_next = NO_LIMIT_KPH

    # lowest road limit on the way to a fork (FORK_HOLD_M)
    self.fork_hold_kph = NO_LIMIT_KPH
    self.fork_hold_type = -1         # nTBTTurnType of that fork
    self.fork_hold_dist = 0.

    # intersection-turn hold past the turn point
    self.turn_armed = 0              # xTurnInfo of the armed turn (1 / 2), 0 = none
    self.turn_hold_info = 0          # xTurnInfo of the turn whose cap is held past the point
    self.turn_last_dist = 0.
    self.turn_hold_m = 0.
    self.turn_armed_heading = 0.     # deg turned towards the armed turn since it armed
    self.turn_hold_heading = 0.      # the same for the held turn
    self.turn_past_m = 1e9           # travelled since the held turn's point

  def set_params(self, mode, speed_turn, turn_end, decel_rate, auto_decel=AUTO_DECEL_FALLBACK):
    """decel_rate in 0.01 m/s^2; 0 or less = 자동 (auto_decel, see auto_decel_rate)."""
    self.autoTurnControl = int(mode)
    self.autoTurnControlSpeedTurn = int(speed_turn)
    self.autoTurnControlTurnEnd = int(turn_end)
    self.autoNaviSpeedDecelRate = float(decel_rate) * 0.01 if decel_rate > 0 else float(auto_decel)

  # ── packet ────────────────────────────────────────────────────────────────
  def update_tbt(self, apilot, now):
    """GuidePoint block of CarrotServ.update(): runs when a packet carries nRoadLimitSpeed."""
    if not isinstance(apilot, dict) or "nRoadLimitSpeed" not in apilot:
      return
    self.last_packet_t = now

    nRoadLimitSpeed = _int(apilot.get("nRoadLimitSpeed"), 20)
    known = nRoadLimitSpeed > 0
    if known:
      if nRoadLimitSpeed > 200:
        nRoadLimitSpeed = (nRoadLimitSpeed - 20) / 10
      elif nRoadLimitSpeed == 120:
        nRoadLimitSpeed = 115  # 120 -> 115 fix bug
    else:
      nRoadLimitSpeed = 30
    if self.nRoadLimitSpeed != nRoadLimitSpeed:
      self.nRoadLimitSpeed_counter += 1
      if self.nRoadLimitSpeed_counter > 5:
        self.nRoadLimitSpeed = nRoadLimitSpeed
    else:
      self.nRoadLimitSpeed_counter = 0
    if self.nRoadLimitSpeed == nRoadLimitSpeed:
      self.road_limit_known = known

    self.nTBTDist = _int(apilot.get("nTBTDist"), 0)
    self.nTBTTurnType = _int(apilot.get("nTBTTurnType"), -1)
    self.nTBTNextRoadWidth = _int(apilot.get("nTBTNextRoadWidth"), 0)
    self.nTBTDistNext = _int(apilot.get("nTBTDistNext"), 0)
    self.nTBTTurnTypeNext = _int(apilot.get("nTBTTurnTypeNext"), -1)
    self._update_tbt()

  def _update_tbt(self):
    if self.nTBTTurnType in TURN_TYPE_MAPPING:
      self.navType, self.navModifier, self.xTurnInfo = TURN_TYPE_MAPPING[self.nTBTTurnType]
    else:
      self.navType, self.navModifier, self.xTurnInfo = "invalid", "", -1

    if self.nTBTTurnTypeNext in TURN_TYPE_MAPPING:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = TURN_TYPE_MAPPING[self.nTBTTurnTypeNext]
    else:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = "invalid", "", -1

    key = (self.nTBTTurnType, self.nTBTDist)
    if self.nTBTDist > 0 and self.xTurnInfo > 0 and key != self._tbt_key:
      same_turn = self._tbt_key is not None and self._tbt_key[0] == self.nTBTTurnType
      lag = self.nTBTDist - self.xDistToTurn
      if not (same_turn and self.xDistToTurn > 0. and 0. < lag <= RESYNC_LAG_M):
        self.xDistToTurn = self.nTBTDist
    self._tbt_key = key
    next_key = (self.nTBTTurnTypeNext, self.nTBTDistNext)
    if self.nTBTDistNext > 0 and self.xTurnInfoNext > 0 and next_key != self._tbt_next_key:
      self.xDistToTurnNext = self.nTBTDistNext + self.xDistToTurn
    self._tbt_next_key = next_key

  # ── per cycle ─────────────────────────────────────────────────────────────
  def update(self, now, v_ego, delta_dist, steering_pressed, steering_torque, steering_angle_deg=None):
    """TBT part of CarrotServ.update_navi(). Returns the ATC speed cap [km/h] (NO_LIMIT_KPH = none).
    steering_angle_deg: left positive, None when not known (the turn hold then ends by distance alone)."""
    self.now = now
    self.xDistToTurn = self.xDistToTurn - delta_dist
    self.xDistToTurnNext = self.xDistToTurnNext - delta_dist

    if now - self.last_packet_t > STALE_S:
      # carrot: active_carrot <= 1 -> xTurnInfo = xTurnInfoNext = -1, nTBTTurnType* = -1
      self.navType = "invalid"
      self.xTurnInfo = self.xTurnInfoNext = -1
      self.nTBTTurnType = self.nTBTTurnTypeNext = -1

    if self.xTurnInfo < 0 or self.xDistToTurn < -50:
      if self.xDistToTurn > 0:
        self.xDistToTurn = 0
      self.xTurnInfo = -1
      self.xDistToTurnNext = 0
      self.xTurnInfoNext = -1

    self._update_turn_hold(delta_dist, steering_angle_deg)
    self._update_fork_hold()

    v_ego_kph = v_ego * 3.6
    atc_desired, self.atcType, self.atcSpeed, self.atcDist = self._update_auto_turn(
      v_ego_kph, self.xTurnInfo, self.xDistToTurn, steering_pressed, steering_torque, True)
    atc_desired_next, _, self.atcSpeedNext, self.atcDistNext = self._update_auto_turn(
      v_ego_kph, self.xTurnInfoNext, self.xDistToTurnNext, steering_pressed, steering_torque, False)

    if self.turn_hold_m > 0. and self._turn_speed() > 0.:
      atc_desired = min(atc_desired, self._turn_speed())

    if self.autoTurnControl not in [2, 3]:    # auto turn speed control
      atc_desired = atc_desired_next = NO_LIMIT_KPH

    if self.autoTurnControl not in [1, 2]:    # auto turn control
      self.atcType = "none"

    self.atc_desired = atc_desired
    self.atc_desired_next = atc_desired_next
    return min(atc_desired, atc_desired_next)

  def _turn_speed(self):
    """Intersection-turn target [km/h] from the setting; 0 = no slowdown."""
    v = self.autoTurnControlSpeedTurn
    return float(max(v, TURN_SPEED_MIN_KPH)) if v > 0 else 0.

  def _update_turn_hold(self, delta_dist, steering_angle_deg=None):
    """Keep the intersection-turn cap for TURN_HOLD_M past the turn point, or until the car is through the corner.

    Armed while a left or right turn is under TURN_ARM_M ahead. The point
    counts as reached when the distance goes to 0 or below, or the instruction
    is replaced (another type, or the distance jumps back up); whatever
    distance was still left is added to the hold.
    """
    if steering_angle_deg is not None:
      left_deg = math.degrees(delta_dist * math.tan(math.radians(steering_angle_deg) / TURN_OUT_STEER_RATIO) / TURN_OUT_WHEELBASE)
      self.turn_armed_heading += left_deg if self.turn_armed == 1 else -left_deg
      self.turn_hold_heading += left_deg if self.turn_hold_info == 1 else -left_deg

    self.turn_past_m += delta_dist
    if self.turn_hold_m > 0.:
      self.turn_hold_m = max(0., self.turn_hold_m - delta_dist)

    if self.turn_armed:
      same = self.xTurnInfo == self.turn_armed
      reached = (not same or self.xDistToTurn <= 0. or
                 self.xDistToTurn > self.turn_last_dist + 5.)
      if reached:
        self.turn_hold_info = self.turn_armed
        self.turn_hold_heading = self.turn_armed_heading
        self.turn_past_m = 0.
        self.turn_armed = 0
        self.turn_hold_m = TURN_HOLD_M + max(0., self.turn_last_dist)
        if same and self.xDistToTurn <= 0.:
          self.turn_hold_m = max(0., TURN_HOLD_M + self.xDistToTurn)
    if self.turn_hold_m > 0. and steering_angle_deg is not None and self.turn_hold_heading >= TURN_OUT_HEADING_DEG:
      wheel_toward = steering_angle_deg if self.turn_hold_info == 1 else -steering_angle_deg
      if wheel_toward < TURN_OUT_WHEEL_DEG:
        self.turn_hold_m = 0.
    if self.xTurnInfo in (1, 2) and 0. < self.xDistToTurn < TURN_ARM_M:
      if self.turn_armed != self.xTurnInfo:
        same_turn = (self.xTurnInfo == self.turn_hold_info and self.xDistToTurn < TURN_SAME_DIST_M and
                     self.turn_past_m < TURN_SAME_TRAVEL_M)
        self.turn_armed_heading = self.turn_hold_heading if same_turn else 0.
      self.turn_armed = self.xTurnInfo
      self.turn_last_dist = float(self.xDistToTurn)

  def _update_fork_hold(self):
    """Remember the lowest road limit seen within FORK_HOLD_M of the fork ahead; passing it or another instruction clears it."""
    if self.xTurnInfo not in (3, 4) or not 0. < self.xDistToTurn <= FORK_HOLD_M:
      self.fork_hold_kph = NO_LIMIT_KPH
      self.fork_hold_type = -1
      return
    if self.nTBTTurnType != self.fork_hold_type or self.xDistToTurn > self.fork_hold_dist + FORK_HOLD_JUMP_M:
      self.fork_hold_kph = NO_LIMIT_KPH
    self.fork_hold_type = self.nTBTTurnType
    self.fork_hold_dist = float(self.xDistToTurn)
    if self.road_limit_known:
      self.fork_hold_kph = min(self.fork_hold_kph, self.nRoadLimitSpeed)

  def _update_auto_turn(self, v_ego_kph, x_turn_info, x_dist_to_turn, steering_pressed, steering_torque,
                        check_steer=False):
    """CarrotServ.update_auto_turn(), unchanged apart from the map switch (not ported) and the forks' speeds."""
    turn_speed = self._turn_speed()  # intersection turns
    straight_speed = self.autoTurnControlSpeedTurn
    fork_speed = self.nRoadLimitSpeed
    left_fork_speed = right_fork_speed = fork_speed
    if fork_speed <= RIGHT_FORK_SLOW_ROAD_KPH:
      if check_steer:   # the instruction ahead, not the one after it
        left_fork_speed = min(fork_speed, self.fork_hold_kph)
      right_fork_speed = min(left_fork_speed, RIGHT_FORK_MAX_KPH)
    stop_speed = 1
    turn_dist_for_speed = self.autoTurnControlTurnEnd * turn_speed / 3.6  # 5
    straight_dist_for_speed = self.autoTurnControlTurnEnd * straight_speed / 3.6
    fork_dist_for_speed = self.autoTurnControlTurnEnd * fork_speed / 3.6  # 5
    left_fork_dist_for_speed = self.autoTurnControlTurnEnd * left_fork_speed / 3.6
    right_fork_dist_for_speed = self.autoTurnControlTurnEnd * right_fork_speed / 3.6
    stop_dist_for_speed = 5
    start_fork_dist = _interp(self.nRoadLimitSpeed, (30, 50, 100), (160, 200, 350))
    start_turn_dist = _interp(self.nTBTNextRoadWidth, (5, 10), (43, 60))
    turn_info_mapping = {
      1: {"type": "turn left", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
      2: {"type": "turn right", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
      5: {"type": "straight", "speed": straight_speed, "dist": straight_dist_for_speed, "start": start_turn_dist},
      3: {"type": "fork left", "speed": left_fork_speed, "dist": left_fork_dist_for_speed, "start": start_fork_dist},
      4: {"type": "fork right", "speed": right_fork_speed, "dist": right_fork_dist_for_speed, "start": start_fork_dist},
      6: {"type": "straight", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
      7: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
      8: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
    }

    default_mapping = {"type": "none", "speed": 0, "dist": 0, "start": 1000}

    mapping = turn_info_mapping.get(x_turn_info, default_mapping)

    atc_type = mapping["type"]
    atc_speed = mapping["speed"]
    atc_dist = mapping["dist"]
    atc_start_dist = mapping["start"]

    if x_dist_to_turn > atc_start_dist:
      atc_type += " prepare"
      if check_steer:
        self.atc_activate_count = min(0, self.atc_activate_count - 1)
    else:
      if check_steer:
        self.atc_activate_count = max(0, self.atc_activate_count + 1)
      if atc_type in ["turn left", "turn right"] and x_dist_to_turn > start_turn_dist:
        atc_type = "atc left" if atc_type == "turn left" else "atc right"

    # carrot: AutoTurnMapChange switches the HUD between map and road here. Not ported.

    if check_steer:
      if 0 <= x_dist_to_turn < atc_start_dist and atc_type in ["fork left", "fork right"]:
        if not self.atc_paused:
          against = steering_pressed and (
            (steering_torque < 0 and atc_type in ["fork left", "atc left"]) or
            (steering_torque > 0 and atc_type in ["fork right", "atc right"]))
          if not against:
            self.cancel_press_t0 = None
          elif self.cancel_press_t0 is None:
            self.cancel_press_t0 = self.now
          elif self.now - self.cancel_press_t0 >= FORK_CANCEL_PRESS_S:
            self.atc_paused = True
      else:
        self.atc_paused = False
        self.cancel_press_t0 = None

      if self.atc_paused:
        atc_type += " canceled"

    atc_desired = NO_LIMIT_KPH
    if atc_speed > 0 and x_dist_to_turn > 0:
      decel = self.autoNaviSpeedDecelRate
      safe_sec = ATC_SAFE_SEC
      atc_desired = min(atc_desired, calculate_current_speed(x_dist_to_turn - atc_dist, atc_speed, safe_sec, decel))

    return atc_desired, atc_type, atc_speed, atc_dist

  def target_turn_info(self):
    """xTurnInfo of whichever instruction sets the cap (as speed_target picks it)."""
    if self.turn_hold_m > 0.:
      return int(self.turn_hold_info)
    if self.atc_desired_next < self.atc_desired:
      return int(self.xTurnInfoNext)
    return int(self.xTurnInfo)

  def speed_target(self):
    """(target speed at the point [km/h], metres to that point) of whichever turn sets the cap."""
    if self.turn_hold_m > 0.:
      return self._turn_speed(), 0.
    if self.atc_desired_next < self.atc_desired:
      return float(self.atcSpeedNext), max(0., float(self.xDistToTurnNext) - float(self.atcDistNext))
    return float(self.atcSpeed), max(0., float(self.xDistToTurn) - float(self.atcDist))
