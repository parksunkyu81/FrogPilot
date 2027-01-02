"""Equinox custom: the 0.8.14 AutoTurnControl slowdown and navigation prompts, planner side.

equinox_nda runs the 0.8.14 AutoTurnControl (TmapNDA turn-by-turn) and publishes its outputs in
equinoxNavi. This takes them on the planner's model frame (20 Hz) and does what 0.8.14's
controlsd did with them:
  - the slowdown: road_speed_limiter._atc_limit (the cap held at the 20 km/h floor, or at the
    turn's own 15-19 km/h target) becomes one more FrogPilot cruise target (equinox_longitudinal_planner.py);
  - cal_max_speed: "ATC 회전 감속중" while the cap holds the car above an intersection turn's
    target, and the one-shot spoken "○○ 감속" as the slowdown starts on an instruction;
  - AtcLaneGuide / prompt_line2 / prompt_action (atc_desire.py, copied below line for line): the
    "좌측/우측 차선으로 이동하세요" and "좌회전/우회전 준비" prompts, the second one spoken.
0.8.14 handed the alert texts over in module globals (PROMPT_STATE, SLOWDOWN_STATE,
SLOW_VOICE_STATE), read by the alert callbacks in the same process. Here the alerts are made in
selfdrived, so the same values go out in equinoxPlan (equinoxAtc*), which raises the events there and
which the callbacks (frogpilot_events.py) read. The texts are English on openpilot 1.0 and a chime stands in for
the voices until those are ported.
What differs (each marked "FrogPilot:"): the lane change inputs come from modelV2.meta and
equinoxModel (equinox_desire.py), not lateralPlan; laneChangeBlocked is a car in the blind
zone on the change side, as 0.8.14 raised it; "enabled" is the planner's long_control_active.
"""
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

from openpilot.frogpilot.selfdrive.car.equinox_always_on_lateral import NON_DRIVING_GEARS
from openpilot.frogpilot.selfdrive.controls.lib.equinox_desire import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT, SideState

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

# FrogPilot: equinoxNavi comes at 10 Hz (0.8.14 roadLimitSpeed: 20 Hz, the same 0.5 s timeout).
# A stale message means no request: a frozen instruction must never keep slowing or steering.
ATC_MSG_TIMEOUT_S = 0.5

# road_speed_limiter.py
ATC_FLOOR_KPH = 20.
ATC_LOW_FLOOR_KPH = 15.

# controlsd.py
ATC_SLOWDOWN_BIND_CLU = 2.0
ATC_SLOW_VOICE_MIN_DIST_M = 40.
ATC_SLOW_VOICE_NEW_M = 30.
ATC_SLOW_VOICE_FLOOR_KPH = 20.
ATC_SLOW_VOICE_LOW_TARGET_KPH = 15.

# ── atc_desire.py, from ATC_LEFT_TYPES to the end of AtcLaneGuide ─────────────────────────────
ATC_LEFT_TYPES = ("turn left", "fork left", "atc left")
ATC_RIGHT_TYPES = ("turn right", "fork right", "atc right")

PROMPT_AUTO, PROMPT_TURN, PROMPT_MANUAL = "auto", "turn", "manual"
# FrogPilot: the alert callbacks read these from equinoxPlan.equinoxAtcPromptKind.
PROMPT_KIND_IDS = {PROMPT_MANUAL: 0, PROMPT_AUTO: 1, PROMPT_TURN: 2}
KNOWN_CORNER_ID = 3   # PROMPT_TURN at a corner the car remembers (equinox_turn_memory.py): it says so
KNOWN_ALONE_ID = 4    # the same without a navigation turn: the driver's blinker, which is on already, says which turn is meant
MEMORY_ALONE = {5: BLINKER_LEFT, 6: BLINKER_RIGHT, 7: BLINKER_LEFT, 8: BLINKER_RIGHT}   # equinoxNavi.turnMemoryStart: equinox_turn_memory.ALONE, AHEAD

LINE2_AUTO = "Tap the turn signal and the car moves over"     # blinker off, a tap would move the car
LINE2_MANUAL = "Navigation: move over yourself"      # blinker off, it would not / label 직접 변경
LINE2_PENDING = "The car moves over soon"                # label 자동 대기
LINE2_SIDE_CAR = "A car is beside you: wait"   # label 옆 차 대기
LINE2_NO_ROOM = "No room to move over"               # label 공간 없음
LINE2_FORK_PUSH = "Push the wheel to move over"


def prompt_line2(live_auto: bool, armed: bool, hold_reason: int,
                 blindspot: bool, pending: bool, fork_push: bool = False) -> str:
  """The lane prompt's second line for this frame (0.8.14 atc_desire.prompt_line2).
  hold_reason: equinox_desire HOLD_SIDE_CAR = 1, HOLD_NO_ROOM = 2."""
  if armed:
    if hold_reason == 1 or blindspot:
      return LINE2_SIDE_CAR
    if hold_reason == 2:
      return LINE2_FORK_PUSH if fork_push else LINE2_NO_ROOM
    return LINE2_PENDING if pending else LINE2_MANUAL
  return LINE2_AUTO if live_auto else LINE2_MANUAL


PROMPT_SHOW, PROMPT_HIDE, PROMPT_END = "show", "hide", "end"


def prompt_action(prompt: int, kind: str, lc_dir: int, armed: bool, changing: bool,
                  blocked: bool) -> str:
  """0.8.14 atc_desire.prompt_action: END the lane prompt once the change on its side is under
  way, HIDE it while the driver changes the other way or a car is in the blind zone."""
  if kind == PROMPT_TURN or prompt == BLINKER_NONE:
    return PROMPT_SHOW
  if changing and lc_dir == prompt:
    return PROMPT_END
  if (armed or changing) and lc_dir not in (BLINKER_NONE, prompt):
    return PROMPT_HIDE
  if blocked:
    return PROMPT_HIDE
  return PROMPT_SHOW


PROMPT_AUTO_SPEED_MIN = 15. / 3.6   # = equinox_desire.ATC_TAP_SPEED_MIN
PROMPT_TURN_M = 60.
TURN_PROMPT_M = 55.
KNOWN_PROMPT_M, KNOWN_PROMPT_S = 12., 6.   # a remembered corner: this far before where the turn begins, some 4 s before the car starts it
TURN_LANE_PROMPT_MIN_M = 110.
TURN_NO_LANE_CHANGE_M = 100.   # = equinox_desire.ATC_TURN_NO_LANE_CHANGE_M
LANE_VOICE_S = 1.              # the voice is asked for this long; soundd then plays it to its end
LANE_VOICE_LONG_S = 2.8        # equinox_atc_lane_*_ko.wav, equinox_atc_known*_ko.wav: no "○○ 감속" before this
SLOW_VOICE_LONG_S = 2.1        # "○○ 감속" (up to 1.6 s, its box 2 s): the lane guide speaks after this


class AtcLaneGuide:
  """0.8.14 atc_desire.AtcLaneGuide: tells the driver once, just before the point, which way the
  navigation goes (one prompt per instruction, PROMPT_S long). FrogPilot: PROMPT_STATE is this
  object's own state (self.state), sent out in equinoxPlan. The lane prompt speaks once."""
  PROMPT_S = 4.
  REARM_S = 5.
  PROMPT_AHEAD_S = 6.
  PROMPT_MIN_M = 45.
  PROMPT_MAX_M = 150.
  # A fork: the blinker came 3 s after the guide (median of 40), so a guide 63 m out had it on at 45 m, after the exit lane
  # had begun to open (equinox_desire.FORK_OPEN_*)
  FORK_PROMPT_MIN_M = 100.
  NEW_INSTR_JUMP_M = 30.

  def __init__(self):
    self.left = SideState("left")
    self.right = SideState("right")
    self.kind = PROMPT_MANUAL
    self.prompted = False
    self.turn_prompted = False
    self.t = 0.
    self.away_t = 0.
    self.prompt = BLINKER_NONE
    self.last_want = BLINKER_NONE
    self.last_dist = 0.
    self.live_auto = False
    self.known = False              # the turn ahead, or being made, is at a corner the car remembers
    self.alone = False              # ... without a navigation turn (without_navigation)
    self.alone_side = BLINKER_NONE  # the corner it was told for, or is to be
    self.alone_m = 0.
    self.alone_t = None             # since it was told, None: not yet
    self.alone_away_t = 0.
    self.to_say = False             # "○측 차선으로 이동, 깜빡이를 켜 주세요" is still to be spoken for this instruction
    self.voice_t = 0.
    self.state = {"kind": PROMPT_MANUAL, "voice": False, "line2": "", "line2_changed": False}

  def _geometry(self, md):
    try:
      lines, probs, edges = md.laneLines, md.laneLineProbs, md.roadEdges
      if len(lines) < 4 or len(probs) < 4 or len(edges) < 2:
        return False
      self.left.update_lane_geometry(lines[0], probs[0], lines[1], edges[0], cur_prob=probs[1])
      self.right.update_lane_geometry(lines[3], probs[3], lines[2], edges[1], cur_prob=probs[2])
    except (ValueError, IndexError, TypeError, AttributeError):
      return False
    return True

  def _pick_kind(self, atc_type, want, v_ego, room_ok, dist_m, is_turn=False):
    if atc_type.startswith(("turn left", "turn right")):
      return PROMPT_TURN
    if atc_type.startswith(("atc left", "atc right")) and 0. < dist_m <= PROMPT_TURN_M:
      return PROMPT_TURN
    if is_turn:
      return PROMPT_MANUAL
    return PROMPT_AUTO if self._tap_moves(want, v_ego, room_ok) else PROMPT_MANUAL

  def _tap_moves(self, want, v_ego, room_ok):
    side = self.left if want == BLINKER_LEFT else self.right
    return bool(room_ok and side.room and v_ego >= PROMPT_AUTO_SPEED_MIN)

  def end_prompt(self):
    self.prompt = BLINKER_NONE
    self.alone = False

  def _speak(self, hold_voice, dt):
    """The lane voice, once for each instruction and later while hold_voice: another voice is being heard."""
    if self.to_say and not hold_voice:
      self.to_say, self.voice_t = False, LANE_VOICE_S
    self.state["voice"] = self.voice_t > 0.
    self.voice_t -= dt

  def trigger_m(self, v_ego, fork=False):
    return min(self.PROMPT_MAX_M, max(self.FORK_PROMPT_MIN_M if fork else self.PROMPT_MIN_M, v_ego * self.PROMPT_AHEAD_S))

  def update(self, atc_type, dist_m, v_ego, left_blinker, right_blinker, dt=DT_MDL, md=None, turn_info=0, other_voice=False, known_m=0., parked=False):
    """known_m: metres to where the car began this turn before, 0 for a corner it does not know.
    parked: nothing can be shown or heard, so an instruction keeps its one prompt for when the car drives."""
    in_instruction = atc_type.startswith(ATC_LEFT_TYPES + ATC_RIGHT_TYPES)
    room_ok = self._geometry(md) if (md is not None and in_instruction) else False
    want = BLINKER_NONE
    if not atc_type.endswith("prepare"):
      if atc_type.startswith(ATC_LEFT_TYPES):
        want = BLINKER_LEFT
      elif atc_type.startswith(ATC_RIGHT_TYPES):
        want = BLINKER_RIGHT

    if want == BLINKER_NONE:
      self.away_t += dt
      if self.away_t >= self.REARM_S:
        self.known = False
        self.prompted = False
        self.turn_prompted = False
      self.prompt = BLINKER_NONE
      return self.prompt
    self.away_t = 0.

    if want != self.last_want or dist_m > max(self.last_dist, 0.) + self.NEW_INSTR_JUMP_M:
      self.prompted = False
      self.turn_prompted = False
      self.known = False
      self.to_say = False
      self.prompt = BLINKER_NONE
    self.last_want = want
    self.last_dist = float(dist_m)
    if parked and self.prompt == BLINKER_NONE:
      return self.prompt
    is_turn = turn_info in (1, 2) or atc_type.startswith(("turn left", "turn right", "atc left", "atc right"))
    self.live_auto = self._tap_moves(want, v_ego, room_ok) and not is_turn
    at_known = 0. < known_m <= max(TURN_PROMPT_M, KNOWN_PROMPT_M + KNOWN_PROMPT_S * v_ego)
    if is_turn and not self.turn_prompted and (0. < dist_m <= TURN_PROMPT_M or at_known):
      self.known = known_m > 0.
      self.prompted = self.turn_prompted = True
      self.t = 0.
      self.prompt = want
      self.kind = PROMPT_TURN
      self.state.update(kind=self.kind, voice=True, line2="", line2_changed=False)
    elif not self.prompted:
      trigger = self.trigger_m(v_ego, fork=atc_type.startswith(("fork left", "fork right")))
      floor = 0.
      if is_turn:
        trigger = trigger if trigger >= TURN_LANE_PROMPT_MIN_M else 0.
        floor = TURN_NO_LANE_CHANGE_M
      if floor < dist_m <= trigger:
        self.prompted = True
        self.t = 0.
        self.prompt = want
        self.kind = self._pick_kind(atc_type, want, v_ego, room_ok, dist_m, is_turn)
        self.state.update(kind=self.kind, voice=False, line2="", line2_changed=False)
        self.to_say, self.voice_t = self.kind != PROMPT_TURN, 0.
    elif self.prompt != BLINKER_NONE:
      self.t += dt
      if self.t >= self.PROMPT_S:
        self.prompt = BLINKER_NONE
    if self.prompt != BLINKER_NONE and self.kind != PROMPT_TURN:
      if left_blinker if want == BLINKER_LEFT else right_blinker:
        self.to_say = False      # it asks for the blinker, which is on
      self._speak(other_voice, dt)
    return self.prompt

  def without_navigation(self, side, left_m, v_ego, hold, turning, dt=DT_MDL):
    """After update(), when that has no prompt: a corner the car remembers comes and the driver's blinker is on, but there is no
    navigation turn. Once for each corner. side: BLINKER_NONE without such a corner. hold: not now (another voice is being heard).
    turning: the turn is being made, its own box is waiting."""
    if side == BLINKER_NONE:
      self.alone_away_t += dt
      if self.alone_away_t >= self.REARM_S:
        self.alone, self.alone_side = False, BLINKER_NONE
      return BLINKER_NONE
    self.alone_away_t = 0.
    if side != self.alone_side or left_m > self.alone_m + self.NEW_INSTR_JUMP_M:
      self.alone, self.alone_t = False, None
    self.alone_side, self.alone_m = side, left_m
    if self.alone_t is None:
      if self.turn_prompted and self.last_want == side:
        return BLINKER_NONE              # the navigation has just told this turn: its point can lie before the place
      if hold or not 0. < left_m <= max(TURN_PROMPT_M, KNOWN_PROMPT_M + KNOWN_PROMPT_S * v_ego):
        return BLINKER_NONE
      self.alone, self.alone_t, self.kind = True, 0., PROMPT_TURN
      self.state.update(kind=self.kind, voice=True, line2="", line2_changed=False)
    else:
      self.alone_t += dt
    if self.alone_t >= (LANE_VOICE_S if turning else self.PROMPT_S):
      self.alone_t = self.PROMPT_S       # once down it stays down
      return BLINKER_NONE
    return side
# ── end of the atc_desire.py copy ────────────────────────────────────────────────────────────


def navi_fresh(sm, now):
  """equinoxNavi received within ATC_MSG_TIMEOUT_S (monotonic now, as SubMaster's rcv_time)."""
  try:
    return sm.recv_time['equinoxNavi'] > 0. and now - sm.recv_time['equinoxNavi'] <= ATC_MSG_TIMEOUT_S
  except (KeyError, AttributeError):
    return False


class EquinoxAtc:
  """What the planner does with equinoxNavi's atc* fields, once per model frame."""

  def __init__(self):
    self.lane_guide = AtcLaneGuide()
    self.target = None              # the cruise target [m/s] for the planner, None = no cap
    self.cap_kph = 0.               # the floored cap [km/h], 0 = none (logged)
    self.turn_slowdown_kph = 0      # "ATC 회전 감속중 / 목표 속도 N km/h"
    self.slow = None                # (atcTargetTurnInfo, target km/h, metres) while it slows
    self.voice_info = 0             # "○○ 감속": raised on this frame, for this instruction
    self.voice_kph = 0
    self.atc_voice_info = 0
    self.atc_voice_dist = 0.
    self.prompt = BLINKER_NONE      # the lane / turn prompt up on this frame (after prompt_action)
    self.slow_voice_t = -1e9        # when "○○ 감속" and the lane guide last spoke
    self.lane_voice_t = -1e9
    self.now = 0.
    self._slowdown_in = None        # (navi, v_ego, v_ego_diff, enabled) for finish_slowdown

  def reset(self):
    self.target = None
    self.cap_kph = 0.
    self.turn_slowdown_kph = 0
    self.slow = None
    self.voice_info = 0
    self.voice_kph = 0
    self.prompt = BLINKER_NONE
    self._slowdown_in = None

  def update(self, sm, now, v_ego, v_ego_diff, long_control_active, frogpilot_toggles):
    mode = frogpilot_toggles.equinox_atc
    if mode not in (1, 2, 3) or not navi_fresh(sm, now):
      self.reset()
      self.lane_guide.end_prompt()
      return
    self.now = now
    navi = sm["equinoxNavi"]
    self._update_slowdown(navi, v_ego, v_ego_diff, long_control_active, mode)
    self._update_prompt(sm, navi, v_ego, mode, frogpilot_toggles)

  def _update_slowdown(self, navi, v_ego, v_ego_diff, enabled, mode):
    """road_speed_limiter._atc_limit: the floored cap. The box and voice follow in finish_slowdown,
    once equinox_speed_limiter has said whether this cap is the one in force (0.8.14 atc_applied)."""
    self.target = None
    self.cap_kph = 0.
    self.turn_slowdown_kph = 0
    self.slow = None
    self.voice_info = 0
    self.voice_kph = 0
    self._slowdown_in = None
    cap_kph = float(navi.atcDesiredSpeed)
    if mode not in (2, 3) or not (0. < cap_kph < 250.):
      return
    target_kph = float(navi.atcTargetSpeed)
    floor_kph = target_kph if ATC_LOW_FLOOR_KPH <= target_kph < ATC_FLOOR_KPH else ATC_FLOOR_KPH
    self.cap_kph = max(cap_kph, floor_kph)
    # FrogPilot: the cap is a cluster speed as in 0.8.14, taken to the planner's true speed the
    # way the speed limit controller does (v_ego_diff = vEgoCluster - vEgo).
    self.target = max(self.cap_kph * CV.KPH_TO_MS - v_ego_diff, 1.)
    self._slowdown_in = (navi, v_ego, v_ego_diff, enabled)

  def finish_slowdown(self, applied):
    """controlsd.cal_max_speed / update_events, the ATC part: applied = the ATC cap won against the
    camera / section / bump caps (equinox_speed_limiter.atc_applied). Call once per frame."""
    self.turn_slowdown_kph = 0
    self.slow = None
    self.voice_info = 0
    self.voice_kph = 0
    if self._slowdown_in is None or not applied:
      return
    navi, v_ego, v_ego_diff, enabled = self._slowdown_in
    target_kph = float(navi.atcTargetSpeed)
    # cal_max_speed: the cap is holding the car (within ATC_SLOWDOWN_BIND_CLU above its speed).
    v_ego_clu_kph = (v_ego + v_ego_diff) * CV.MS_TO_KPH
    if self.cap_kph < v_ego_clu_kph + ATC_SLOWDOWN_BIND_CLU:
      target = target_kph
      if 0. < target < ATC_SLOW_VOICE_LOW_TARGET_KPH:
        target = ATC_SLOW_VOICE_FLOOR_KPH
      if target > 0. and v_ego * CV.MS_TO_KPH > target + 1.:
        if int(navi.xTurnInfo) in (1, 2):
          self.turn_slowdown_kph = int(round(target_kph))
        self.slow = (int(navi.atcTargetTurnInfo), int(round(target)), float(navi.atcTargetDist))

    if not enabled:
      self.turn_slowdown_kph = 0
      return
    # update_events: "○○ 감속", once per instruction as the slowdown starts.
    if self.slow is not None and self.slow[0] > 0:
      info, kph, dist = self.slow
      new_instr = info != self.atc_voice_info or dist > self.atc_voice_dist + ATC_SLOW_VOICE_NEW_M
      if self.now - self.lane_voice_t < LANE_VOICE_LONG_S:
        return                       # later, if it still slows then
      if new_instr and dist >= ATC_SLOW_VOICE_MIN_DIST_M:
        self.slow_voice_t = self.now
        self.voice_info = info
        self.voice_kph = kph
      self.atc_voice_info = info
      self.atc_voice_dist = dist

  def _update_prompt(self, sm, navi, v_ego, mode, frogpilot_toggles):
    """controlsd.update_events, the AtcLaneGuide part. FrogPilot: lateralPlan's lane change
    fields come from modelV2.meta and equinoxModel (equinox_desire.py)."""
    guide = self.lane_guide
    self.prompt = BLINKER_NONE
    if mode not in (1, 2) or not frogpilot_toggles.equinox_lane_change:
      guide.end_prompt()
      return
    cs = sm["carState"]
    parked = cs.gearShifter in NON_DRIVING_GEARS
    atc_type = str(navi.atcType)
    md = sm["modelV2"]
    remembers = frogpilot_toggles.equinox_turn_memory == 2
    alone = MEMORY_ALONE.get(int(navi.turnMemoryStart), BLINKER_NONE) if remembers and frogpilot_toggles.equinox_turn_desire else BLINKER_NONE
    prompt = guide.update(atc_type, float(navi.xDistToTurn), v_ego, cs.leftBlinker, cs.rightBlinker,
                          md=md, turn_info=int(navi.xTurnInfo),
                          other_voice=self.now - self.slow_voice_t < SLOW_VOICE_LONG_S,
                          known_m=float(navi.turnMemoryDist) if remembers and int(navi.turnMemoryStart) not in MEMORY_ALONE else 0., parked=parked)
    spoken = guide.kind != PROMPT_TURN or guide.known and guide.t < LANE_VOICE_S
    if prompt != BLINKER_NONE and spoken and guide.state["voice"] and self.now - self.lane_voice_t > LANE_VOICE_LONG_S:
      self.lane_voice_t = self.now
    fpm = sm["equinoxModel"]
    lc_state = md.meta.laneChangeState
    direction = md.meta.laneChangeDirection
    lc_armed = lc_state == LaneChangeState.preLaneChange
    lc_changing = lc_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if prompt != BLINKER_NONE:
      guide.alone = False                # the navigation's own
    else:
      hold = parked or lc_changing or self.now - self.slow_voice_t < SLOW_VOICE_LONG_S or self.now - self.lane_voice_t < LANE_VOICE_LONG_S
      prompt = guide.without_navigation(alone, float(navi.turnMemoryDist), v_ego, hold, int(fpm.equinoxTurnLatched) == alone)
      if prompt != BLINKER_NONE and guide.alone_t == 0.:
        self.lane_voice_t = self.now
    lc_dir = BLINKER_LEFT if direction == LaneChangeDirection.left else \
      (BLINKER_RIGHT if direction == LaneChangeDirection.right else BLINKER_NONE)
    lc_blocked = lc_armed and ((cs.leftBlindspot and lc_dir == BLINKER_LEFT) or
                               (cs.rightBlindspot and lc_dir == BLINKER_RIGHT))
    state = guide.state
    action = prompt_action(prompt, state.get("kind"), lc_dir, lc_armed, lc_changing, lc_blocked)
    if action == PROMPT_END:
      guide.end_prompt()
      prompt = BLINKER_NONE
    if prompt != BLINKER_NONE and state.get("kind") != PROMPT_TURN:
      left = prompt == BLINKER_LEFT
      line2 = prompt_line2(
        live_auto=guide.live_auto,
        armed=lc_armed and lc_dir == prompt,
        hold_reason=int(fpm.equinoxLaneChangeHoldReason),
        blindspot=bool(cs.leftBlindspot if left else cs.rightBlindspot),
        pending=bool(fpm.equinoxAutoLaneChangePending),
        fork_push=atc_type.startswith(("fork left", "fork right")) and not atc_type.endswith("prepare"))
      if not state.get("line2"):
        state["line2"] = line2
      elif line2 != state["line2"]:
        state.update(line2=line2, line2_changed=True)
    if action != PROMPT_HIDE:
      self.prompt = prompt

  def fill(self, plan):
    """equinoxPlan equinoxAtc* fields."""
    state = self.lane_guide.state
    plan.equinoxAtcCapKph = float(self.cap_kph)
    plan.equinoxAtcTurnSlowdownKph = int(self.turn_slowdown_kph)
    plan.equinoxAtcVoiceInfo = int(self.voice_info)
    plan.equinoxAtcVoiceKph = int(self.voice_kph)
    plan.equinoxAtcPrompt = int(self.prompt)
    kind = state.get("kind")
    kind_id = KNOWN_CORNER_ID if self.lane_guide.known and kind == PROMPT_TURN else PROMPT_KIND_IDS.get(kind, 0)
    plan.equinoxAtcPromptKind = KNOWN_ALONE_ID if self.lane_guide.alone else kind_id
    plan.equinoxAtcPromptVoice = bool(state.get("voice"))
    plan.equinoxAtcPromptLine2 = str(state.get("line2") or "")
    plan.equinoxAtcPromptLine2Changed = bool(state.get("line2_changed"))
