"""Equinox custom: everything the driving screen shows, worked out once per frame from the messages. Nothing here draws.

From equinox-custom's equinox_hud_data.cc, equinox_hud.cc (updateState) and equinox_turn_memory_pin.h. What 1.0 does not have is left out: the
curve speed, conditional experimental mode, the Traffic profile, and FrogPilot's own road names (the phone's are shown) and speed limits. The phone's
road limit is not shown, as before: it can stay at one value for kilometres.
"""
import math

from dataclasses import dataclass, field
from enum import IntEnum

from opendbc.car.structs import car
from openpilot.cereal import log

GearShifter = car.CarState.GearShifter
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
ThermalStatus = log.DeviceState.ThermalStatus

MS_TO_KPH = 3.6
KPA_PER_PSI = 6.89476

# equinoxNavi comes at 10 Hz with or without a phone. Older than this, equinox_nda itself has stopped; no packet for NDA_LINK_S, the link is gone.
NDA_MESSAGE_S, NDA_LINK_S = 2., 6.
FRESH_S = 1.
BUMP = 22                         # camType
BUMP_PLACEHOLDER_M = 150          # the phone sends this for a bump just passed
DESIRE_TURN_LEFT, DESIRE_TURN_RIGHT = 1, 2


def rounded(value):
  """As C++ rounds: halves away from 0."""
  return int(math.floor(abs(value) + .5)) * (-1 if value < 0 else 1)


def clamp(value, low, high):
  return max(low, min(high, value))


@dataclass
class HudData:
  started: bool = False
  # beside the clock
  lat_accel_factor: float = 0.
  friction: float = 0.
  steer_ratio: float = 0.
  # speed panel
  v_ego: float = 0.               # m/s
  v_ego_kph: float = 0.
  a_ego: float = 0.
  cruise_set: bool = False
  cruise_kph: float = 0.
  apply_kph: float = 0.           # what openpilot drives to, after cameras, sections, bumps and turns
  # tiles
  pedal_out: float = 0.           # the comma pedal command, 0 to .85
  steer_out: float = 0.           # 0 to 1 of the largest torque
  gas_pressed: bool = False
  brake_pressed: bool = False
  park_brake: bool = False        # the car holds itself: Auto Hold, or the park brake in P
  engaged: bool = False
  launch_active: bool = False
  engine_brake: bool = False
  brake_place: int = 0            # 1 this brake was saved, 2 a remembered place ahead, 3 it eases the pedal
  long_active: bool = False       # engaged and not paused by MAIN; a brake press does not count
  lat_active: bool = False
  t_follow: float = 0.
  relaxed: bool = False
  pedal_auto: bool = False
  pedal_level: int = 1            # 0 LOW, 1 MID, 2 HIGH
  launch_boost: bool = False
  # device: levels 0 normal, 1 warning, 2 danger
  device_seen: bool = False
  temp_c: int = 0
  cpu_pct: int = 0
  memory_pct: int = 0
  temp_level: int = 0
  cpu_level: int = 0
  memory_level: int = 0
  # the car
  car_seen: bool = False
  gear_shifter: str = "unknown"
  gear: int = 0
  gear_target: int = 0
  engine_rpm: int = 0
  fuel_level_pct: float = 0.      # 0 unknown
  fuel_cut: bool = False
  fuel_cut_pct: int = 0           # share of this drive's moving time
  tire_psi: tuple = (0, 0, 0, 0)  # left front, right front, left rear, right rear; 0 unknown
  dpf_regen: bool = False
  dpf_minutes_left: int = -1      # 0 any moment now, below that unknown
  dpf_soot: int = 0               # %, 0 unknown
  steering_angle: float = 0.
  steering_pressed: bool = False
  blindspot_left: bool = False
  blindspot_right: bool = False
  # the phone
  nda_fresh: bool = False
  nda_active: int = 0
  is_highway: bool = False
  cam_type: int = 0
  cam_limit: int = 0
  cam_dist: int = 0
  sec_limit: int = 0
  sec_dist: int = 0
  bump_dist: int = 0
  turn_info: int = 0              # 1 left, 2 right, 3 / 4 fork, 5 rotary, 6 toll gate, 7 U-turn, 8 destination
  dist_to_turn: float = 0.
  go_pos_dist: int = 0            # m to the destination, 0 without a route
  go_pos_time: int = 0            # s
  tbt_text: str = ""
  sdi_descr: str = ""
  road_name: str = ""
  atc_type: str = ""
  # the car ahead
  lead: bool = False
  lead_d: float = 0.
  lead_v: float = 0.
  lead_target_d: int = 0


def is_fresh(sm, service, now, age=FRESH_S):
  return sm.recv_frame[service] > 0 and now - sm.recv_time[service] <= age


def nda_alive(sm, now):
  return is_fresh(sm, "equinoxNavi", now, NDA_MESSAGE_S)


def nda_fresh(sm, now):
  return nda_alive(sm, now) and 0. <= sm["equinoxNavi"].lastPacketAgeS < NDA_LINK_S


def usage_level(pct):
  return 2 if pct >= 85 else 1 if pct >= 70 else 0


def fill(sm, now, toggles, started):
  """started: carState has come since the ignition."""
  CS, CC, plan, selfdrive = sm["carState"], sm["carControl"], sm["equinoxPlan"], sm["selfdriveState"]
  eq, long_plan, out = sm["equinoxCarState"], sm["frogpilotLongitudinalPlan"], sm["carOutput"].actuatorsOutput
  d = HudData(started=started)

  torque = sm["lateralTorqueParameters"]
  d.lat_accel_factor, d.friction, d.steer_ratio = torque.latAccelFactorFiltered, torque.frictionCoefficientFiltered, sm["vehicleParameters"].steerRatio

  d.v_ego = max(CS.vEgo, 0.)
  d.v_ego_kph = max((CS.vEgoCluster if CS.vEgoCluster != 0. else CS.vEgo) * MS_TO_KPH, 0.)
  d.a_ego = CS.aEgo
  d.cruise_kph = CS.vCruiseCluster
  d.cruise_set = 0. < d.cruise_kph < 255.
  d.apply_kph = long_plan.vCruise * MS_TO_KPH

  plan_fresh = is_fresh(sm, "equinoxPlan", now)
  d.pedal_out = out.gas
  d.steer_out = min(abs(out.torque), 1.)
  d.gas_pressed, d.brake_pressed = CS.gasPressed, CS.brakePressed
  d.engaged = selfdrive.enabled
  d.launch_active = plan_fresh and plan.equinoxLaunchActive
  d.brake_place = plan.equinoxBrakePlace if plan_fresh else 0
  d.lat_active = CC.latActive
  d.t_follow = long_plan.tFollow
  d.relaxed = selfdrive.personality == log.LongitudinalPersonality.relaxed
  setting = getattr(toggles, "equinox_pedal_level", 1)
  d.pedal_auto = setting == 3
  d.pedal_level = clamp(plan.equinoxPedalLevel if d.pedal_auto else setting, 0, 2)
  d.launch_boost = bool(getattr(toggles, "equinox_launch_boost", False))

  device = sm["deviceState"]
  d.device_seen = sm.recv_frame["deviceState"] > 0
  cpu = list(device.cpuUsagePercent)
  d.temp_c, d.cpu_pct, d.memory_pct = rounded(device.maxTempC), sum(cpu) // len(cpu) if cpu else 0, device.memoryUsagePercent
  d.cpu_level, d.memory_level = usage_level(d.cpu_pct), usage_level(d.memory_pct)
  d.temp_level = {"ok": 0, "warmDEPRECATED": 1}.get(str(device.thermalStatus), 2)

  d.car_seen = is_fresh(sm, "equinoxCarState", now)
  d.gear_shifter = str(CS.gearShifter)
  d.steering_angle, d.steering_pressed = CS.steeringAngleDeg, CS.steeringPressed
  d.blindspot_left, d.blindspot_right = CS.leftBlindspot, CS.rightBlindspot
  d.park_brake = eq.equinoxParkBrake
  d.long_active = d.engaged and not eq.equinoxMainPaused
  d.dpf_minutes_left = eq.equinoxDpfRegenLeft
  if eq.equinoxTripMovingTime > 0.:
    d.fuel_cut_pct = clamp(rounded(100. * eq.equinoxTripFuelCutTime / eq.equinoxTripMovingTime), 0, 99)
  if d.car_seen:
    d.engine_brake = eq.equinoxEbHolding
    d.gear, d.gear_target, d.engine_rpm = eq.equinoxGear, eq.equinoxGearTarget, rounded(eq.equinoxEngineRpm)
    d.fuel_level_pct, d.fuel_cut = eq.equinoxFuelLevel, eq.equinoxFuelCut
    d.tire_psi = tuple(rounded(kpa / KPA_PER_PSI) for kpa in (eq.equinoxTirePressureLF, eq.equinoxTirePressureRF,
                                                              eq.equinoxTirePressureLR, eq.equinoxTirePressureRR))
    d.dpf_regen, d.dpf_soot = eq.equinoxDpfRegen == 2, eq.equinoxDpfSoot

  navi = sm["equinoxNavi"]
  d.nda_fresh = nda_fresh(sm, now)
  if d.nda_fresh:
    d.nda_active, d.is_highway = navi.active, navi.isHighway
    d.sec_limit, d.sec_dist = navi.sectionLimitSpeed, navi.sectionLeftDist
    d.turn_info, d.dist_to_turn, d.go_pos_dist, d.go_pos_time = navi.xTurnInfo, navi.xDistToTurn, navi.goPosDist, navi.goPosTime
    d.tbt_text, d.sdi_descr, d.road_name, d.atc_type = (str(t).strip() for t in (navi.tbtMainText, navi.sdiDescr, navi.posRoadName, navi.atcType))
  # a remembered camera needs no phone: the car slows for it, so its sign shows
  if d.nda_fresh or (nda_alive(sm, now) and navi.camFromMemory):
    d.cam_type, d.cam_limit, d.cam_dist = navi.camType, navi.camLimitSpeed, navi.camLimitSpeedLeftDist
  if d.nda_fresh:
    bump = navi.bumpLeftDist
    if bump <= 0 and d.cam_type == BUMP:
      bump = d.cam_dist
    d.bump_dist = bump if bump > 0 and bump != BUMP_PLACEHOLDER_M else 0

  lead = sm["radarState"].leadOne
  d.lead = lead.present and bool(sm.valid["radarState"])
  d.lead_d, d.lead_v = lead.dRel, lead.vLead
  d.lead_target_d = int(max(plan.equinoxDesiredGap, 0.)) if plan_fresh else 0
  return d


class Icon(IntEnum):
  ACCEL = 0
  DECEL = 1
  BRAKE = 2
  BOOST = 3
  ENGINE_BRAKE = 4
  HOLD = 5
  FUEL_CUT = 6
  PLACE_SAVED = 7
  PLACE_AHEAD = 8
  PLACE_EASING = 9


class PedalState:
  """What the 페달 상태 tile shows: the driver's brake, the launch assist, the pedal (the driver's gas or the command), otherwise coasting.
  Engine braking only while it really holds the pedal down. From accelerating to coasting after a moment, so that a short dip does not flash."""
  ON, OFF, HOLD_S = .03, .015, .5

  def __init__(self):
    self.state = Icon.DECEL
    self.low_since = None

  def update(self, d, now):
    if d.pedal_out > self.OFF:
      self.low_since = None
    elif self.low_since is None:
      self.low_since = now
    if d.brake_pressed:
      self.state = Icon.BRAKE
    elif d.launch_active:
      self.state = Icon.BOOST
    elif d.gas_pressed:
      self.state = Icon.ACCEL
    elif d.engine_brake:
      self.state = Icon.ENGINE_BRAKE
    elif d.pedal_out > self.ON:
      self.state = Icon.ACCEL
    elif self.state in (Icon.ACCEL, Icon.BOOST):
      if self.low_since is not None and now - self.low_since >= self.HOLD_S:
        self.state = Icon.DECEL
    else:
      self.state = Icon.DECEL

  def icon(self, d):
    icon = self.state
    if icon == Icon.DECEL and d.park_brake and d.gear_shifter == "drive":
      icon = Icon.HOLD            # not the red arrow
    elif d.fuel_cut and not d.gas_pressed and icon not in (Icon.BRAKE, Icon.BOOST):
      icon = Icon.FUEL_CUT        # a light pedal command can still leave the engine without fuel
    if not d.gas_pressed and self.state != Icon.BOOST:
      if d.brake_place == 1:
        return Icon.PLACE_SAVED
      if d.brake_place in (2, 3) and not d.brake_pressed:
        return Icon.PLACE_AHEAD if d.brake_place == 2 else Icon.PLACE_EASING
    return icon


class LeadState:
  """The numbers of the car ahead and how close it is: 0 yellow, 1 orange, 2 red. Redder at once, back after HOLD_S."""
  HOLD_S = .5

  def __init__(self):
    self.info, self.danger, self.since = "", 0, -1e9

  def update(self, d, now):
    self.info, danger = "", 0
    if d.lead:
      dist, speed = max(d.lead_d, 0.), max(d.lead_v, 0.)
      target = f" (목표: {d.lead_target_d})" if d.lead_target_d > 0 else ""
      gap = dist / d.v_ego if d.v_ego > 1. else None
      self.info = f"{dist:.0f} 미터{target} | {speed * MS_TO_KPH:.0f} km | " + ("-- s" if gap is None else f"{gap:.2f} s")
      closing = d.v_ego - d.lead_v
      ttc = dist / closing if closing > .5 else 1e3
      if gap is None:
        danger = int(dist < 2.)
      elif gap < .8 or ttc < 2.5:
        danger = 2
      elif gap < 1.2 or ttc < 4.:
        danger = 1
    if danger >= self.danger or now - self.since >= self.HOLD_S:
      self.danger, self.since = danger, now


@dataclass
class Blink:
  """The blinker on the border, and its label. stage: 0 blue (the driver moves over), 1 / 2 orange (2 blinks faster), 3 red (blocked), 4 green."""
  side: int = 0                   # 1 left, 2 right, 3 both
  lit: bool = False
  stage: int = 0
  label: str = ""


STAGE_COLORS = ((0, 180, 255), (255, 140, 0), (255, 140, 0), (255, 40, 40), (0, 230, 90))


class LaneStage:
  TURN_HOLD_S = .6
  SLOW, NOT_SLOW = 10 / 3.6, 12 / 3.6       # steering stops below the first and is back above the second

  def __init__(self):
    self.turn_t, self.slow = -1e9, False

  def update(self, sm, now, toggles):
    CS = sm["carState"]
    side = int(CS.leftBlinker) + 2 * int(CS.rightBlinker)
    if side == 0:
      return Blink()
    stage, label = (1, "") if side == 3 else self._stage(sm, now, toggles)
    period = .46 if stage == 2 else .8
    return Blink(side, now % period / period < .55, stage, label)

  def _stage(self, sm, now, toggles):
    CS, meta, model, navi = sm["carState"], sm["modelV2"].meta, sm["equinoxModel"], sm["equinoxNavi"]
    ours = model.equinoxLaneChangeActive and is_fresh(sm, "equinoxModel", now)
    state, direction = meta.laneChangeState, meta.laneChangeDirection
    changing = state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    armed = state == LaneChangeState.preLaneChange
    held = model.equinoxLaneChangeHoldReason if ours else 0
    engaged = sm["selfdriveState"].enabled
    fresh = nda_fresh(sm, now)
    atc, dist = (str(navi.atcType), navi.xDistToTurn) if fresh else ("", 0.)
    atc_lane = atc.startswith(("fork ", "atc ", "turn ")) and "prepare" not in atc

    # the turn given to the driving model comes in pulses
    if engaged and ours and model.equinoxDesire in (DESIRE_TURN_LEFT, DESIRE_TURN_RIGHT):
      self.turn_t = now
    turning = engaged and now - self.turn_t <= self.TURN_HOLD_S
    way = "left" if CS.leftBlinker else "right"
    turn_wait = engaged and not turning and not changing and atc.startswith((f"atc {way}", f"turn {way}")) and 0. < dist <= 500.

    if changing:
      return 2, ""                          # openpilot's own alert says it
    if turning or turn_wait:
      if CS.vEgo < self.SLOW:
        self.slow = True
      elif CS.vEgo > self.NOT_SLOW:
        self.slow = False
      if self.slow:
        return 3, "직접 회전"
      if turning:
        return 2, "회전 중"
      return (1, "회전 자동 시작") if ours and model.equinoxTurnAutoReady else (3, "직접 회전")
    if armed:
      if direction == LaneChangeDirection.none:
        return 0, ""                        # just changed, the blinker still on: a push starts nothing
      if held == 1 or (CS.leftBlindspot if direction == LaneChangeDirection.left else CS.rightBlindspot):
        return 3, "옆 차 대기"
      if held == 2:
        return 3, "공간 없음"
      if ours and model.equinoxAutoLaneChangePending:
        return 4, "자동 대기"
      # no change starts close to the point of a turn or fork
      near = (atc.startswith(("fork left", "fork right")) and 0. < dist <= 60.) or \
             (atc.startswith(("turn left", "turn right", "atc left", "atc right")) and 0. < dist <= 100.)
      return 0, "직접 변경" if atc_lane or near else "핸들 밀기"
    if engaged and CS.vEgo < self.SLOW:
      low = getattr(toggles, "equinox_lane_change_low_speed", 30)
      kph = 15 if atc_lane else (low if low in (40, 50, 60) else 30) if getattr(toggles, "nudgeless", False) else 10
      return 0, f"{kph}km/h+"
    return 0, ""


class Pin(IntEnum):
  """What the turn memory does at the corner ahead, in the order of a turn."""
  NONE = 0
  LOG = 1                         # knows it but starts nothing
  BLINKER = 2                     # would start the turn, the driver's blinker is not on
  NEAR = 3
  TURNING = 4


@dataclass
class PinInput:
  mode: int = 0                   # EquinoxTurnMemory: 0 off, 1 log only, 2 on
  can_start: bool = False
  side: int = 0                   # 1 left, 2 right
  dist: float = 0.                # m to where the turn begins, 0 unknown corner, below 0 past it
  left: bool = False              # blinkers
  right: bool = False
  latched: int = 0


def pin_state(i):
  if i.mode <= 0 or i.side not in (1, 2) or i.dist == 0.:
    return Pin.NONE
  acts = i.mode == 2 and i.can_start
  if acts and i.latched == i.side:
    return Pin.TURNING
  if i.dist < 0.:
    return Pin.NONE
  if not acts:
    return Pin.LOG
  return Pin.NEAR if (i.left, i.right) == (i.side == 1, i.side == 2) else Pin.BLINKER


class TurnPin:
  """What of it is on the screen. The signals alone are too quick to read, so once a corner is shown, it stays through the whole turn and a little
  longer, and no colour or number goes back at once."""
  LINGER_S, STATE_MIN_S, DIST_MIN_S, DONE_M = 3., 2., 1., 10.

  def __init__(self):
    self.state, self.side, self.dist = Pin.NONE, 0, 0
    self.seen = self.state_t = self.dist_t = -1e9
    self.turned = False

  def update(self, i, now):
    if i.mode <= 0:
      self.__init__()
      return
    state, side = pin_state(i), i.side
    if self.turned and side == self.side and state != Pin.TURNING and i.dist < self.DONE_M:
      state = Pin.NONE            # the corner just made
    elif self.state == Pin.NONE:
      self.turned = False
    if self.state != Pin.NONE and i.mode == 2 and i.can_start and i.latched == self.side:
      state, side = Pin.TURNING, self.side            # the place is gone, the turn is not

    if state == Pin.NONE:
      if now - self.seen >= self.LINGER_S:
        self.state = Pin.NONE
      elif self.state == Pin.BLINKER and (i.left if self.side == 1 else i.right):
        self.state = Pin.NEAR
      return

    other = self.state == Pin.NONE or side != self.side
    self.seen = now
    if other or (state != self.state and (state > self.state or now - self.state_t >= self.STATE_MIN_S)):
      self.state, self.side, self.state_t, self.turned = state, side, now, state == Pin.TURNING
    if i.dist > 0. and (other or now - self.dist_t >= self.DIST_MIN_S):
      dist = 10 if i.dist < 15. else 10 * int(i.dist / 10. + .5)
      if other or dist != self.dist:
        self.dist, self.dist_t = dist, now

  @staticmethod
  def read(sm, now, toggles):
    CS, navi, model = sm["carState"], sm["equinoxNavi"], sm["equinoxModel"]
    ours = model.equinoxLaneChangeActive and is_fresh(sm, "equinoxModel", now)
    steering = sm["selfdriveState"].active or sm["equinoxCarState"].equinoxLateralActive
    i = PinInput(mode=getattr(toggles, "equinox_turn_memory", 0), left=CS.leftBlinker, right=CS.rightBlinker,
                 latched=model.equinoxTurnLatched if ours else 0)
    i.can_start = bool(ours and steering and getattr(toggles, "equinox_atc", 0) in (1, 2) and getattr(toggles, "equinox_turn_desire", False))
    # 5 to 8: a known corner without a navigation turn, left is odd. It needs no phone.
    alone = 5 <= navi.turnMemoryStart <= 8
    if nda_alive(sm, now) if alone else nda_fresh(sm, now):
      i.side = (1 if navi.turnMemoryStart % 2 else 2) if alone else navi.xTurnInfo
      i.dist = navi.turnMemoryDist
    return i


@dataclass
class HudState:
  """All of it, kept between the frames."""
  data: HudData = field(default_factory=HudData)
  pedal: PedalState = field(default_factory=PedalState)
  lead: LeadState = field(default_factory=LeadState)
  lane: LaneStage = field(default_factory=LaneStage)
  pin: TurnPin = field(default_factory=TurnPin)
  blink: Blink = field(default_factory=Blink)
  marks: int = 0                  # taps on the RPM tile in this drive
  mark_t: float = -1e9

  def update(self, sm, now, toggles, started):
    self.data = fill(sm, now, toggles, started)
    self.pedal.update(self.data, now)
    self.lead.update(self.data, now)
    self.blink = self.lane.update(sm, now, toggles)
    self.pin.update(TurnPin.read(sm, now, toggles), now)

  def mark(self, now):
    """Taps less than 5 s apart are one, as in the PC replay."""
    self.marks += int(self.marks == 0 or now - self.mark_t >= 5.)
    self.mark_t = now
