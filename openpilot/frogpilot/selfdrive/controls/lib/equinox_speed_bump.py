# Equinox custom: 0.8.14 selfdrive/speed_bump_planner.py (P2, docs/equinox/hud_port_design.md). Since 2027-01-02 the speed is
# 30 km/h, not 20, and the slowdown starts later, from the coasting measured on that day's drives.
# Used by equinox_speed_limiter.py; no openpilot imports, so it runs the same here.
"""방지턱 감속 계획 -- 방지턱마다 '인식 -> 감속 -> 통과(해제)' 이벤트로 움직인다.

방지턱 하나의 흐름 (phase):
  idle      방지턱 없음. 제한 없음.
  approach  TmapNda가 방지턱을 알려줌(이벤트 detect). 미리 페달을 떼서 타력으로 줄인다:
            목표 = 지금부터 타력만으로 SLOW_DIST_M 지점에 BUMP_SPEED_KPH가 되는 속도
            (실측 타력 감속 COAST_DECEL로 계산). 평지에서 40/50/60km/h면 방지턱 약 63/138/229m
            앞에서 페달을 뗀다 (2027-01-02 전에는 목표 20km/h에 121/192/277m).
  slow      방지턱 SLOW_DIST_M(10m) 안(이벤트 slow): 목표 BUMP_SPEED_KPH(30km/h).
  between   방지턱을 넘음(이벤트 pass). 목표를 BETWEEN_SPEED_KPH(30km/h)로 그대로 유지한다.
            방지턱 속도와 사이 속도가 같아서 연달아 있는 방지턱은 30km/h 한 속도로 이어
            넘는다(줄였다 올렸다 하지 않는다).
              * 다음 방지턱이 NEAR_NEXT_M 안에서 보이면(detect) 30km/h를 유지한 채 다가가고,
                그 방지턱 10m 안에서 다시 slow.
              * NEXT_WAIT_M(25m) 동안 다음 방지턱이 안 보이거나 멀면 마지막 방지턱으로 보고
                제한을 푼다(이벤트 release).
            풀린 뒤 상한은 크루즈 설정 속도로 한 번에 뛰지 않고 RESUME_KPH_S로 올라간다(resume).
            넘은 지 CHAIN_M 안에 다음 방지턱이 보이면 그 사이를 달릴 속도(cruise_kph)를 하나 정한다:
            올리고, CRUISE_HOLD_S 동안 유지하고, 타력으로 줄이기에 거리가 딱 맞는 속도. 그래서
            방지턱 사이에서 가속하다 바로 줄이지 않는다 (2027-01-02, 간격 130~470m).
            TmapNda는 넘은 뒤 다음 방지턱을 늦게 알린다: 2026-11 로그(방지턱 202개 통과)에서
            다음 방지턱 보고가 들어온 109건 중 15m 안 87건, 25m 안 97건, 그 뒤는 40m 이상
            떨어진 별개 방지턱이었다. 15m에서 풀면 다음 방지턱 앞에서 가속했다 다시 줄였다.
            예전 설계(2026-11-23까지): 방지턱 10km/h, 사이 17~20km/h, 대기 15m.

이번 프레임에 일어난 이벤트는 self.events에 담긴다 (speed_bump.jsonl에 그대로 기록).

내비 거리만 믿지 않고 자체 주행거리(v_ego 적분)로 남은 거리를 추정한다.
  - TmapNda는 방지턱 거리가 0 이하가 되면 150m 고정값을 넣어 보낸다(새 방지턱으로 받지 않음).
  - TMAP은 방지턱을 지나기 전에 SDI를 지우거나, 지난 뒤에도 잠깐 옛 거리를 보내기도 한다.
그래서
  - 추적 중에는 '더 짧게 보고된 거리'만 받아들이고, 보고가 끊겨도 적분으로 계속 간다.
  - 통과 후 새 방지턱은 '위치'로 구분한다: 위치 = 누적주행거리 + 보고거리.
      * 지난 방지턱 위치 + MIN_GAP_M 안쪽이면 지난 방지턱의 늦은 보고로 보고 무시
      * 보고값이 NEW_JUMP_M 이상 뛰어오르면(1m -> 46m처럼 다음 항목으로 넘어감) 바로 채택
        (두 번째 보고를 기다리던 때는 1~4초 늦게 잡았다)
      * 서서히 나타난 위치는 CONFIRM_TRAVEL_M 동안 유지돼야 채택

외부 의존성 없음(단위 테스트 가능).
"""
import math

KPH_TO_MS = 1. / 3.6
SPEED_BUMP_CAM_TYPE = 22

# 페달을 뗐을 때 타력 감속 (구간 상한 km/h, m/s²). 2027-01-02 주행(route 70, 71)에서 openpilot이 페달을
# 1초 넘게 뗀 113초의 구간별 중앙값을 평지로 환산: 30~40km/h 0.57~0.59, 40~60 0.46~0.53, 60~70 0.42~0.44.
# 목표 30km/h 아래 구간은 쓰이지 않는다. 내리막 1도는 감속을 약 0.17 줄인다: 그만큼 빠르게 넘는다.
COAST_DECEL = ((40., 0.55), (60., 0.47), (1e9, 0.43))


def coast_start_kph(end_kph, dist_m, table=COAST_DECEL):
  """dist_m 동안 페달을 떼고 타력만으로 가서 end_kph가 되려면 지금 몇 km/h여야 하는가.

  목표 속도를 이 값으로 두면, 딱 필요한 지점에서 페달이 떨어지고 그 뒤로는 타력으로
  end_kph까지 내려간다.
  """
  x = max(0., dist_m)
  v = end_kph * KPH_TO_MS
  for upper_kph, decel in table:
    v_hi = upper_kph * KPH_TO_MS
    if v_hi <= v:
      continue
    need = (v_hi ** 2 - v ** 2) / (2. * decel)
    if x <= need:
      return math.sqrt(v ** 2 + 2. * decel * x) / KPH_TO_MS
    x -= need
    v = v_hi
  return v / KPH_TO_MS


def coast_distance(from_kph, end_kph, table=COAST_DECEL):
  """from_kph에서 페달을 떼고 end_kph가 될 때까지 가는 거리(m). coast_start_kph의 반대."""
  x, v = 0., end_kph
  for upper_kph, decel in table:
    v_hi = min(upper_kph, from_kph)
    if v_hi > v:
      x += (v_hi ** 2 - v ** 2) * KPH_TO_MS ** 2 / (2. * decel)
      v = v_hi
  return x


class SpeedBumpPlanner:
  BUMP_SPEED_KPH = 30.     # 2027-01-02 요청으로 20에서 올림. 그날 운전자가 브레이크로 맞춘 통과 속도는 중앙값 35km/h
  SLOW_DIST_M = 10.        # 방지턱 이 거리 안에서 목표 BUMP_SPEED_KPH. 보고된 거리의 오차(대개 3~7m)만큼의 여유
  COAST_DECEL = COAST_DECEL
  # 페달을 떼고 실제로 줄기 시작하기까지의 지연 보상: 이만큼 앞 위치 기준으로 목표 계산
  LOOKAHEAD_S = 1.0
  BETWEEN_SPEED_KPH = BUMP_SPEED_KPH  # 방지턱 사이 상한 (= 방지턱 속도: 연달아 있으면 한 속도로 넘는다)
  BETWEEN_MIN_KPH = BUMP_SPEED_KPH    # 방지턱 사이에서 다음 방지턱 SLOW_DIST_M 지점까지 지킬 속도
  # 방지턱 사이를 달릴 속도. 8초는 2027-01-02 route 70의 방지턱 간격 12곳에서 운전자가 스스로 낸 최고
  # 속도와 가장 잘 맞은 값 (차이의 중앙값 0.2km/h, 이 속도가 없으면 5.5km/h 빠름).
  CHAIN_M = 500.           # 방지턱을 넘은 지 이 거리 안에 보인 방지턱에만 쓴다
  CRUISE_HOLD_S = 8.       # 그 속도로 달리는 시간
  CRUISE_ACCEL = 0.5       # [m/s²] 거기까지 올리는 가속
  CRUISE_OVER_KPH = 2.     # 운전자가 엑셀로 이만큼 넘기면 그 속도를 유지한다
  RESUME_KPH_S = 2.0       # 풀린 뒤 상한이 오르는 빠르기
  RESUME_DONE_KPH = 10.    # 상한이 차보다 이만큼 높으면 더는 가속을 막지 않는다: 끝
  RAMP_KPH_S = 3.0         # 넘은 뒤 BETWEEN_SPEED_KPH까지 초당 3km/h (두 값이 같으면 쓰이지 않음)
  NEXT_WAIT_M = 25.        # 넘은 뒤 다음 방지턱 보고를 기다리는 거리. 없으면 release (마지막 방지턱).
  NEAR_NEXT_M = 90.        # 다음 방지턱이 이 안이면 방지턱 사이(between)로 이어 간다. 이 거리부터 _cruise_between이 30을 넘는다
  # 보고된 거리는 얼마간 전 위치 기준이다 (GPS 지연 + TMAP 갱신 1Hz + TmapNda 전송 2Hz).
  # 통과 판단에만 이만큼의 주행거리를 빼 준다 (2026-11-16 분석).
  REPORT_LATENCY_S = 0.5
  # 보고는 1~2Hz로만 바뀐다. 위치 확인은 값이 바뀐 순간에만 하고 허용 오차도 한 주기
  # 동안 달리는 거리만큼 넓힌다.
  REPORT_PERIOD_S = 1.0
  PASS_MARGIN_M = 3.       # 방지턱 지점을 이만큼 지나면 통과로 판단 (지연 보정 후라 짧게)
  MIN_GAP_M = 15.          # 지난 방지턱에서 이만큼 이상 앞이어야 새 방지턱 후보 (GPS 지연 여유 포함)
  NEW_JUMP_M = 5.          # 보고값이 이만큼 뛰어오르면 다음 방지턱 항목으로 넘어간 것
  PLACEHOLDER_DIST = 150   # TmapNda가 거리 0 이하에서 넣는 고정값: 새 방지턱으로 받지 않는다
  CONFIRM_TRAVEL_M = 3.    # 서서히 나타난 후보의 위치 확인에 필요한 주행 거리
  CONFIRM_TOL_M = 3.       # 후보 위치 허용 오차의 기본값 (+ 속도 x REPORT_PERIOD_S)
  COAST_WITHOUT_REPORT_M = 150.  # 보고가 끊겨도 이 거리 안이면 적분으로 계속 추적
  MAX_DT = 0.2

  def __init__(self):
    self.reset()

  def reset(self):
    self.tracking = False       # 다가가는 방지턱이 있음 (approach 또는 slow)
    self.est_dist = 0.
    self.last_t = None
    self.odo = 0.               # 누적 주행거리(m)
    self.passed_pos = None      # 지난 방지턱 위치(odo 기준). None = 통과 이력 없음
    self.candidate = None       # (후보 위치, 처음 본 시점 odo)
    self.last_reported = None   # 직전 보고값 (값이 바뀌었는지 = 새 보고인지 판단)
    self.between = False        # 방지턱 사이 구간 (넘은 뒤 BETWEEN_SPEED_KPH 상한)
    self.ramp_kph = self.BUMP_SPEED_KPH
    self.between_start_odo = 0.
    self.last_pass_odo = None   # 마지막으로 방지턱을 넘은 곳 (_clear_history가 지우지 않는다)
    self.cruise_kph = None      # 다음 방지턱까지 달릴 속도
    self.resume_kph = None      # 풀린 뒤 오르는 상한
    self.bump_no = 0            # 인식한 방지턱 번호 (로그용)
    self.events = []            # 이번 프레임의 이벤트: detect / slow / pass / release / lost
    self._slow = False

  @property
  def phase(self):
    if self.tracking and self._slow:
      return 'slow'
    if self.between:
      return 'between'
    if self.tracking:
      return 'approach'
    return 'idle'

  @property
  def active(self):
    """제한을 걸고 있는가 (controlsd가 방지턱 목표를 필터 없이 바로 따른다)."""
    return self.phase != 'idle'

  @property
  def recovering(self):
    return self.between

  @property
  def recover_kph(self):
    return self.ramp_kph if self.between else None

  @property
  def left_dist(self):
    """다가가는 방지턱까지 남은 거리(m). 없으면 0."""
    return max(0., self.est_dist) if self.tracking else 0.

  def _clear_history(self):
    self.passed_pos = None
    self.candidate = None

  def _accept_new(self, reported, fresh, jumped, v_ego_ms):
    if reported == self.PLACEHOLDER_DIST:
      return False               # TmapNda 고정값
    if self.passed_pos is None:
      return True
    pos = self.odo + reported
    if pos < self.passed_pos + self.MIN_GAP_M:
      self.candidate = None      # 지난 방지턱의 늦은 보고
      return False
    if jumped:
      self._clear_history()      # 다음 항목으로 넘어감: 바로 채택
      return True
    if not fresh:
      return False               # 반복된 옛 값으로는 위치를 판단하지 않는다
    tol = self.CONFIRM_TOL_M + v_ego_ms * self.REPORT_PERIOD_S
    if self.candidate is None or abs(pos - self.candidate[0]) > tol:
      self.candidate = (pos, self.odo)   # 새 후보(또는 위치가 흔들림: 다시 확인)
      return False
    if self.odo - self.candidate[1] < self.CONFIRM_TRAVEL_M:
      return False
    self._clear_history()
    return True

  @classmethod
  def coast_kph(cls, dist_m):
    """dist_m 동안 페달을 떼고 타력만으로 가면 SLOW_DIST_M 지점에서 BUMP_SPEED_KPH가 되는 속도.

    dist_m은 방지턱까지 남은 거리. SLOW_DIST_M 안쪽은 BUMP_SPEED_KPH.
    """
    return coast_start_kph(cls.BUMP_SPEED_KPH, dist_m - cls.SLOW_DIST_M, cls.COAST_DECEL)

  def _cruise_between(self, v_ego_ms):
    """지금 속도에서 올리고, CRUISE_HOLD_S 동안 유지하고, 타력으로 줄여 다음 방지턱에 닿는 가장 높은 속도(km/h)."""
    left = self.est_dist - v_ego_ms * self.LOOKAHEAD_S - self.SLOW_DIST_M
    kph = self.BUMP_SPEED_KPH
    while kph < 120.:
      v = (kph + 1.) * KPH_TO_MS
      need = max(0., v ** 2 - v_ego_ms ** 2) / (2. * self.CRUISE_ACCEL) + v * self.CRUISE_HOLD_S + \
             coast_distance(kph + 1., self.BUMP_SPEED_KPH, self.COAST_DECEL)
      if need > left:
        break
      kph += 1.
    return kph

  def _smooth(self, target, v_ego_ms, dt):
    """방지턱 사이의 상한: 달릴 속도(cruise_kph)와 풀린 뒤 오르는 상한(resume_kph)을 목표에 더한다."""
    v_kph = v_ego_ms / KPH_TO_MS
    if 'pass' in self.events:
      self.last_pass_odo = self.odo
      self.resume_kph = None
    if 'release' in self.events:
      self.resume_kph = max(self.BUMP_SPEED_KPH, v_kph)
    elif self.resume_kph is not None:
      self.resume_kph = max(self.resume_kph + self.RESUME_KPH_S * dt, v_kph)
      if self.resume_kph > v_kph + self.RESUME_DONE_KPH:
        self.resume_kph = None

    if not self.tracking:
      self.cruise_kph = None
    elif 'detect' in self.events and self.last_pass_odo is not None and self.odo - self.last_pass_odo < self.CHAIN_M:
      self.cruise_kph = self._cruise_between(v_ego_ms)
    if self.cruise_kph is not None and v_kph > self.cruise_kph + self.CRUISE_OVER_KPH:
      self.cruise_kph = v_kph

    caps = [c for c in (target, self.cruise_kph, self.resume_kph) if c is not None]
    return min(caps) if caps else None

  def _target(self, v_ego_ms):
    if self.tracking and self._slow:
      return self.BUMP_SPEED_KPH
    target = None
    if self.tracking:
      # 미리 페달 떼기: 응답 지연만큼 앞 위치 기준.
      # 방지턱 사이에서는 SLOW_DIST_M 지점에 BETWEEN_MIN_KPH로 닿게만 줄인다.
      end_kph = self.BETWEEN_MIN_KPH if self.between else self.BUMP_SPEED_KPH
      plan_m = self.est_dist - v_ego_ms * self.LOOKAHEAD_S - self.SLOW_DIST_M
      target = coast_start_kph(end_kph, plan_m, self.COAST_DECEL)
    if self.between:
      if target is None:
        # 다음 방지턱이 아직 안 보임: TmapNda는 넘은 뒤 0.5~4초 늦게 다음 방지턱을 알려
        # 대개 25~45m 앞에서야 보인다. 그동안 BETWEEN_MIN_KPH에서 기다린다.
        target = min(self.ramp_kph, self.BETWEEN_MIN_KPH)
      else:
        target = min(target, self.ramp_kph)
    return target

  def update(self, cam_type, reported_dist, v_ego_ms, now):
    """매 프레임 호출. 제한 중이면 목표 속도(km/h), 아니면 None."""
    self.events = []
    dt = 0. if self.last_t is None else min(max(now - self.last_t, 0.), self.MAX_DT)
    self.last_t = now
    v_ego_ms = max(0., v_ego_ms)
    self.odo += v_ego_ms * dt

    bump_report = cam_type == SPEED_BUMP_CAM_TYPE and reported_dist is not None and reported_dist > 0
    fresh = bump_report and reported_dist != self.last_reported
    jumped = bump_report and (self.last_reported is None or
                              reported_dist >= self.last_reported + self.NEW_JUMP_M)
    self.last_reported = reported_dist if bump_report else None
    if not self.tracking and cam_type != SPEED_BUMP_CAM_TYPE:
      # 방지턱 정보가 사라졌다 = 지난 방지턱과의 연결 끊김. 다음 방지턱은 바로 받는다.
      self._clear_history()

    if self.between:
      self.ramp_kph = min(self.BETWEEN_SPEED_KPH, self.ramp_kph + self.RAMP_KPH_S * dt)

    # 1) 인식: 새 방지턱
    if not self.tracking and bump_report and \
       self._accept_new(float(reported_dist), fresh, jumped, v_ego_ms):
      self.tracking = True
      self._slow = False
      self.est_dist = float(reported_dist)
      self.bump_no += 1
      self.events.append('detect')
      if self.between and self.est_dist > self.NEAR_NEXT_M:
        self.between = False       # 다음 방지턱이 멀다: 방지턱 사이 상한 해제
        self.events.append('release')

    # 2) 추적: 거리 갱신, SLOW_DIST_M 진입, 통과
    if self.tracking:
      if 'detect' not in self.events:
        self.est_dist -= v_ego_ms * dt
        if bump_report:
          self.est_dist = min(self.est_dist, float(reported_dist))
        elif self.est_dist > self.COAST_WITHOUT_REPORT_M:
          self.tracking = False      # 멀리서 정보가 끊김: 추적 포기
          self.events.append('lost')
      if self.tracking and not self._slow and self.est_dist <= self.SLOW_DIST_M:
        self._slow = True
        self.events.append('slow')
      # 지연 보정은 통과 판단에만, 그 순간의 속도로 한다.
      if self.tracking and self.est_dist <= -self.PASS_MARGIN_M + v_ego_ms * self.REPORT_LATENCY_S:
        self.tracking = False
        self._slow = False
        self.passed_pos = self.odo + self.est_dist
        self.candidate = None
        self.between = True
        # 지금 속도에서부터 올린다(BETWEEN_MIN_KPH까지만): 방지턱 속도부터 다시 올리면 따라잡는 2~3초 동안
        # 페달이 떨어져 14 -> 12km/h로 처졌다 (2026-11-17 주행).
        self.ramp_kph = min(max(self.BUMP_SPEED_KPH, v_ego_ms / KPH_TO_MS), self.BETWEEN_MIN_KPH)
        self.between_start_odo = self.odo
        self.events.append('pass')

    # 3) 방지턱 사이: 다음 방지턱이 안 보이면 해제
    if self.between and not self.tracking and \
       self.odo - self.between_start_odo >= self.NEXT_WAIT_M:
      self.between = False
      self.events.append('release')

    return self._smooth(self._target(v_ego_ms), v_ego_ms, dt)
