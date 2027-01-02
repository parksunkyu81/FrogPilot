"""Equinox custom: the driving screen. What it shows for which messages, that it paints, and that a failure brings openpilot's own screen back."""
import os

os.environ["RAYLIB_BACKEND"] = "headless"

from types import SimpleNamespace as N
from unittest import mock

import numpy as np

from openpilot.cereal import custom, log, messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.frogpilot.selfdrive.ui.onroad import equinox_hud as eh, equinox_hud_draw as draw, equinox_hud_state as hs
from openpilot.frogpilot.selfdrive.ui.onroad.equinox_hud_state import Icon, Pin
from openpilot.selfdrive.ui.ui_state import ui_state

SERVICES = ("carState", "carControl", "carOutput", "deviceState", "equinoxCarState", "equinoxModel", "equinoxNavi", "equinoxPlan",
            "frogpilotLongitudinalPlan", "lateralTorqueParameters", "modelV2", "radarState", "selfdriveState", "vehicleParameters")
RECT = N(x=30., y=30., width=2100., height=1020.)


class Messages(dict):
  def __init__(self, now=100.):
    super().__init__({name: getattr(messaging.new_message(name), name) for name in SERVICES})
    self.recv_frame, self.valid = dict.fromkeys(SERVICES, 1), dict.fromkeys(SERVICES, True)
    self.at(now)

  def at(self, now):
    self.recv_time = dict.fromkeys(SERVICES, now)


def toggles(**values):
  return N(**{"equinox_hud": True, "equinox_pedal_level": 1, "equinox_launch_boost": True, "equinox_turn_memory": 2, "equinox_atc": 1,
              "equinox_turn_desire": True, "nudgeless": False, "equinox_lane_change_low_speed": 30} | values)


def route_ahead(sm, **values):
  navi = sm["equinoxNavi"]
  for name, value in ({"active": 1, "xTurnInfo": 2, "xDistToTurn": 430., "goPosDist": 23400, "goPosTime": 1630, "posRoadName": "중앙대로"} | values).items():
    setattr(navi, name, value)


class TestEquinoxHudState(OpenpilotTestCase):
  def fill(self, sm, now=100., **values):
    return hs.fill(sm, now, toggles(**values), True)

  def test_a_phone_that_is_gone_shows_nothing_but_a_remembered_camera(self):
    sm = Messages()
    navi = sm["equinoxNavi"]
    route_ahead(sm, camType=1, camLimitSpeed=60, camLimitSpeedLeftDist=300)
    assert self.fill(sm).cam_limit == 60 and draw.turn_shown(self.fill(sm))
    for age in (-1., 6.5):
      navi.lastPacketAgeS = age
      d = self.fill(sm)
      assert (d.cam_limit, d.go_pos_dist, d.road_name) == (0, 0, "") and not draw.turn_shown(d)
    navi.camFromMemory = True
    assert self.fill(sm).cam_limit == 60
    assert self.fill(sm, now=103.).cam_limit == 0                     # equinox_nda itself has stopped

  def test_the_bump_just_passed_is_not_ahead(self):
    sm = Messages()
    for left, cam_type, cam_dist, shown in ((80, 0, 0, 80), (hs.BUMP_PLACEHOLDER_M, 0, 0, 0), (0, hs.BUMP, 60, 60), (0, hs.BUMP, hs.BUMP_PLACEHOLDER_M, 0)):
      route_ahead(sm, bumpLeftDist=left, camType=cam_type, camLimitSpeedLeftDist=cam_dist)
      assert self.fill(sm).bump_dist == shown

  def test_old_car_data_is_not_shown(self):
    sm = Messages()
    sm["equinoxCarState"].equinoxGear = 5
    sm["equinoxCarState"].equinoxTirePressureLF = 241.
    assert (self.fill(sm).gear, self.fill(sm).tire_psi[0]) == (5, 35)
    assert (self.fill(sm, now=102.).gear, self.fill(sm, now=102.).tire_psi[0]) == (0, 0)
    assert draw.gear_text(self.fill(sm, now=102.))[0] == "--"

  def test_main_pauses_acc_but_the_brake_does_not(self):
    sm = Messages()
    sm["selfdriveState"].enabled = True
    sm["carState"].brakePressed = True
    assert self.fill(sm).long_active
    sm["equinoxCarState"].equinoxMainPaused = True
    assert not self.fill(sm).long_active

  def test_pedal_level(self):
    sm = Messages()
    sm["equinoxPlan"].equinoxPedalLevel = 2
    for setting, auto, level in ((0, False, 0), (1, False, 1), (3, True, 2)):
      d = self.fill(sm, equinox_pedal_level=setting)
      assert (d.pedal_auto, d.pedal_level) == (auto, level)

  def test_pedal_icon(self):
    pedal, d = hs.PedalState(), hs.HudData(gear_shifter="drive")

    def icon(now, **values):
      for name, value in values.items():
        setattr(d, name, value)
      pedal.update(d, now)
      return pedal.icon(d)
    assert icon(0., pedal_out=.2) == Icon.ACCEL
    assert icon(.1, pedal_out=0.) == Icon.ACCEL == icon(.5)           # a short dip does not flash
    assert icon(.7) == Icon.DECEL
    assert icon(.8, engine_brake=True) == Icon.ENGINE_BRAKE
    assert icon(.9, fuel_cut=True) == Icon.FUEL_CUT
    assert icon(1., brake_place=2) == Icon.PLACE_AHEAD
    assert icon(1.1, brake_place=3) == Icon.PLACE_EASING
    assert icon(1.2, brake_pressed=True) == Icon.BRAKE
    assert icon(1.3, brake_place=1) == Icon.PLACE_SAVED
    assert icon(1.4, brake_pressed=False, brake_place=0, fuel_cut=False, engine_brake=False, park_brake=True) == Icon.HOLD
    assert icon(1.5, gas_pressed=True) == Icon.ACCEL
    assert icon(1.6, gas_pressed=False, launch_active=True) == Icon.BOOST

  def test_the_car_ahead_turns_red_at_once_and_back_later(self):
    lead = hs.LeadState()
    far = hs.HudData(lead=True, lead_d=50., lead_v=20., v_ego=20., lead_target_d=33)
    near = hs.HudData(lead=True, lead_d=12., lead_v=20., v_ego=20.)
    lead.update(far, 0.)
    assert (lead.danger, lead.info) == (0, "50 미터 (목표: 33) | 72 km | 2.50 s")
    lead.update(near, .1)
    assert (lead.danger, lead.info) == (2, "12 미터 | 72 km | 0.60 s")
    lead.update(far, .3)
    assert lead.danger == 2
    lead.update(far, .7)
    assert lead.danger == 0
    lead.update(hs.HudData(), 2.)
    assert (lead.danger, lead.info) == (0, "")

  def test_blinker_label(self):
    sm, lane = Messages(), hs.LaneStage()
    CS, model, meta = sm["carState"], sm["equinoxModel"], sm["modelV2"].meta
    now = 100.

    def shown(**values):
      nonlocal now
      now += 1.
      sm.at(now)
      blink = lane.update(sm, now, toggles(**values))
      return blink.stage, blink.label
    CS.vEgo = 20.
    assert lane.update(sm, now, toggles()).side == 0
    CS.leftBlinker, sm["selfdriveState"].enabled, model.equinoxLaneChangeActive = True, True, True
    assert shown() == (0, "")
    meta.laneChangeState, meta.laneChangeDirection = log.LaneChangeState.preLaneChange, log.LaneChangeDirection.left
    assert shown() == (0, "핸들 밀기")
    CS.leftBlindspot = True
    assert shown() == (3, "옆 차 대기")
    CS.leftBlindspot, model.equinoxLaneChangeHoldReason = False, 2
    assert shown() == (3, "공간 없음")
    model.equinoxLaneChangeHoldReason, model.equinoxAutoLaneChangePending = 0, True
    assert shown() == (4, "자동 대기")
    meta.laneChangeState = log.LaneChangeState.laneChangeStarting
    assert shown() == (2, "")
    meta.laneChangeState = log.LaneChangeState.off
    route_ahead(sm, atcType="turn left", xTurnInfo=1, xDistToTurn=200.)
    assert shown() == (3, "직접 회전")
    model.equinoxTurnAutoReady = True
    assert shown() == (1, "회전 자동 시작")
    model.equinoxDesire = hs.DESIRE_TURN_LEFT
    assert shown() == (2, "회전 중")
    CS.vEgo = 2.
    assert shown() == (3, "직접 회전")
    model.equinoxDesire, sm["equinoxNavi"].atcType = 0, ""
    assert [shown(nudgeless=n, equinox_lane_change_low_speed=s)[1] for n, s in ((False, 30), (True, 30), (True, 50), (True, 5))] == \
           ["10km/h+", "30km/h+", "50km/h+", "30km/h+"]
    CS.rightBlinker = True
    assert shown() == (1, "")

  def test_corner_pin_through_a_turn(self):
    pin = hs.TurnPin()

    def see(now, **values):
      pin.update(hs.PinInput(**{"mode": 2, "can_start": True, "side": 1} | values), now)
      return pin.state, pin.dist
    assert see(0., dist=132.) == (Pin.BLINKER, 130)
    assert see(.1, dist=118.) == (Pin.BLINKER, 130)                   # the number stays for a second
    assert see(1.2, dist=104., left=True) == (Pin.NEAR, 100)
    assert see(1.3, dist=96.) == (Pin.NEAR, 100)                      # nor does the colour go back at once
    assert see(3.5, dist=12., left=True) == (Pin.NEAR, 10)
    assert see(4., dist=-2., latched=1)[0] == Pin.TURNING
    assert see(5., side=0, latched=1)[0] == Pin.TURNING
    assert see(7.9, side=0)[0] == Pin.TURNING
    assert see(8.1, side=0)[0] == Pin.NONE
    assert see(9., mode=1, dist=80.) == (Pin.LOG, 80)
    assert see(9.1, mode=0, dist=80.)[0] == Pin.NONE

  def test_taps_close_together_are_one_mark(self):
    state = hs.HudState()
    for now, marks in ((10., 1), (12., 1), (16., 1), (21.5, 2)):
      state.mark(now)
      assert state.marks == marks


class TestEquinoxHudDraw(OpenpilotTestCase):
  def paint(self, sheet=None, width=2141, parked=False, icon=Icon.ACCEL, pin=None, label="", **values):
    state = hs.HudState()
    state.data = hs.HudData(**{"started": True, "device_seen": True, "car_seen": True, "gear_shifter": "drive", "gear": 4,
                                "nda_fresh": True, "nda_active": 1} | values)
    state.pedal.state, state.blink = icon, hs.Blink(1, True, 0, label)
    if pin is not None:
      state.pin.state, state.pin.side, state.pin.dist = pin
    sheet = sheet or draw.Sheet(1020 / 1040, budget=9.)
    sheet.frame()
    found = draw.pictures(sheet, state, draw.Layout(width), 100., 1798800000., parked)
    for sprite in found:
      h, w = sprite.pixels.shape
      assert sprite.pixels.dtype == np.uint32 and sprite.left >= 0 and sprite.top >= 0
      assert sprite.left + w <= width * 1020 / 1040 + 1 and sprite.top + h <= 1021
      rgba = sprite.pixels.view(np.uint8).reshape(h, w, 4).astype(int)
      assert (rgba[..., :3] <= rgba[..., 3:] + 1).all()               # multiplied by alpha, as rl.cpu.blit takes them
    return sheet, found

  def test_everything_paints_inside_the_screen(self):
    route = {"turn_info": 2, "dist_to_turn": 430., "go_pos_dist": 23400, "go_pos_time": 1630, "tbt_text": "초량2동", "road_name": "중앙대로", "atc_type": "turn right"}
    sizes = []
    for width in (2141, 1835):
      for icon in Icon:
        self.paint(width=width, icon=icon, fuel_cut=icon == Icon.FUEL_CUT)
      for turn in range(9):
        self.paint(width=width, **route | {"turn_info": turn})
      for state in (Pin.LOG, Pin.BLINKER, Pin.NEAR, Pin.TURNING):
        self.paint(width=width, pin=(state, 1, 120), label="회전 자동 시작")
      for board in ({"bump_dist": 90}, {"cam_type": 17, "cam_dist": 200}, {"cam_type": 1, "cam_limit": 110, "cam_dist": 1200},
                    {"sec_limit": 80, "sec_dist": 900}):
        self.paint(width=width, **board)
      self.paint(width=width, dpf_regen=True, blindspot_left=True, blindspot_right=True, **route | {"sdi_descr": "시속 50km 단속 카메라 (초등학교 앞 구간단속 종점)"})
      sizes.append(len(self.paint(width=width)[1]))
    assert sizes[0] - sizes[1] == 5                                   # gear, RPM and the three boxes need the room

  def test_only_what_changes_is_painted_again(self):
    sheet, _ = self.paint(v_ego_kph=50.)
    painted = sheet.painted
    self.paint(sheet, v_ego_kph=50.3)
    assert sheet.painted == painted
    self.paint(sheet, v_ego_kph=51.)
    assert sheet.painted == painted + 1

  def test_painting_is_spread_over_frames_and_nothing_waits_forever(self):
    sheet = draw.Sheet(1., budget=0.)
    for frame in range(60):
      self.paint(sheet, v_ego_kph=float(frame), engine_rpm=frame * 10)           # the speed changes every frame
      assert sheet.painted <= frame + 1
    _, all_of_it = self.paint(v_ego_kph=1.)
    assert len(self.paint(sheet, v_ego_kph=1.)[1]) == len(all_of_it)

  def test_the_summary_takes_the_place_of_the_navigation(self):
    route = {"turn_info": 1, "dist_to_turn": 90., "go_pos_dist": 900, "go_pos_time": 90}
    assert len(self.paint(**route)[1]) - len(self.paint(parked=True, **route)[1]) == 1

  def test_the_alert_box_stands_between_the_label_and_the_cards(self):
    label = draw.Box(0, draw.LABEL_Y - 58, 0, 116)
    for width in (2141, 1835):
      layout = draw.Layout(width)
      for text1, text2 in (("좌회전 준비", "내비 안내 · 깜빡이를 켜 주세요"), ("차선을 변경합니다", ""),
                           ("내비 카메라 속도로 미리 줄이기를 그만합니다", "가스를 자주 밟으셔서 껐습니다")):
        box = draw.alert_box(draw.Sheet(1., budget=9.), text1, text2, draw.ALERT_AMBER, layout)
        h, w = box.pixels.shape
        assert abs(box.left + w / 2 - width / 2) < 2 and w < 600
        assert box.top > label.y + label.h and box.top + h < draw.NDA_TOP

  def test_which_alerts_stand_in_the_middle(self):
    ours, comma = custom.FrogPilotOnroadEvent.OnroadEvent.EventName, log.OnroadEvent.EventName
    names = {*ours.schema.enumerants, *comma.schema.enumerants, "equinoxNaviLink", "equinoxCameraBrake"}
    assert draw.ALERT_TURNS | draw.ALERT_MOVES | draw.ALERT_NOTICES | draw.ALERT_BLOCKED <= names
    for alert_type, status, look in (("equinoxAtcPromptLeft/warning", 1, draw.ALERT_AMBER), ("equinoxAtcSlowVoice/warning", 0, draw.ALERT_AMBER),
                                     ("equinoxTurningRight/warning", 0, draw.ALERT_GREEN), ("laneChange/warning", 0, draw.ALERT_GREEN),
                                     ("laneChangeBlocked/warning", 1, draw.ALERT_RED), ("equinoxSteerLimit/permanent", 1, draw.ALERT_AMBER),
                                     ("equinoxNaviLink/permanent", 0, draw.ALERT_GREEN),
                                     ("steerTempUnavailable/softDisable", 2, None), ("fcw/permanent", 2, None), ("", 0, None)):
      assert draw.alert_look(alert_type, status) is look, alert_type

  def test_pill_goes_above_the_mark_where_it_would_hit_the_bottom(self):
    top, above = draw.lead_top(500, 540, 75, 1020, False)
    assert (top, above) == (550, False)
    top, above = draw.lead_top(860, 900, 75, 1020, False)
    assert (top, above) == (775, True)
    assert draw.lead_top(790, 835, 75, 1020, True)[1] and not draw.lead_top(790, 835, 75, 1020, False)[1]


class TestEquinoxHud(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.sm, self.now = Messages(), 100.
    self.sm["selfdriveState"].enabled = True
    self.params, self.reloads = {"LongitudinalPersonality": 1, "EquinoxPedalLevel": 1, "EquinoxLaunchBoost": False}, mock.Mock()
    params = N(get=lambda key, **_: self.params[key], get_bool=lambda key: self.params[key], put=lambda key, value, **_: self.params.update({key: value}),
               put_bool=lambda key, value, **_: self.params.update({key: value}))
    self.put, self.rl = mock.Mock(), mock.MagicMock(spec=eh.rl)
    for patch in (mock.patch.object(eh, "rl", self.rl), mock.patch.object(eh, "draw_pixels", self.put),
                  mock.patch.object(eh.time, "monotonic", lambda: self.now),
                  mock.patch.object(ui_state, "sm", self.sm), mock.patch.object(ui_state, "frogpilot_toggles", toggles(), create=True),
                  mock.patch.object(ui_state, "params", params), mock.patch.object(ui_state, "started_time", 1.),
                  mock.patch.object(ui_state, "request_toggles_update", self.reloads), mock.patch.object(eh, "cloudlog"),
                  mock.patch.object(ui_state, "received_since_started", lambda _: True)):
      patch.start()
      self.addCleanup(patch.stop)
    self.hud = eh.EquinoxHud()
    self.hud.new_drive()

  def draw(self, frames=1):
    for _ in range(frames):
      self.now += .05
      self.sm.at(self.now)
      self.put.reset_mock()
      self.hud._render(RECT)

  def tap(self, x, y):
    return self.hud.press(RECT, N(x=RECT.x + x, y=RECT.y + y))

  def test_off_it_does_nothing(self):
    ui_state.frogpilot_toggles = toggles(equinox_hud=False)
    self.draw()
    assert not self.hud.on and not self.put.called and not self.tap(100, 550)
    ui_state.frogpilot_toggles = None
    assert not self.hud.on

  def test_it_draws_at_whole_pixels(self):
    self.draw(30)
    assert self.put.call_count > 15
    for call in self.put.call_args_list:
      _, x, y, _ = call.args
      assert x == int(x) and y == int(y)

  def test_a_failure_brings_the_own_screen_back_until_the_next_drive(self):
    with mock.patch.object(eh.draw, "pictures", side_effect=ValueError):
      self.draw()
    assert not self.hud.on
    self.hud.new_drive()
    assert not self.hud.on
    ui_state.started_time = 2.
    self.hud.new_drive()
    assert self.hud.on

  def test_alerts(self):
    turning = N(text1="좌회전 중", text2="", alert_type="equinoxTurningLeft/warning", status=0)
    other = N(text1="충돌 위험", text2="", alert_type="fcw/permanent", status=2)
    assert not self.hud.draw_alert(RECT, turning)                     # nothing drawn yet: the band
    self.draw(30)
    self.put.reset_mock()
    assert self.hud.draw_alert(RECT, turning) and self.put.call_count == 1
    assert not self.hud.draw_alert(RECT, other) and not self.hud.draw_alert(RECT, None) and self.put.call_count == 1
    assert "alert" not in self.hud._sheet.kept
    with mock.patch.object(eh.draw, "alert_box", side_effect=ValueError):
      assert not self.hud.draw_alert(RECT, turning)
    assert not self.hud.on and not self.hud.draw_alert(RECT, turning)

  def test_taps(self):
    self.draw()
    marks = mock.Mock()
    self.hud.on_bookmark = marks
    assert self.tap(100, 550) and self.params["LongitudinalPersonality"] == log.LongitudinalPersonality.relaxed
    assert self.tap(100, 550) and self.params["LongitudinalPersonality"] == log.LongitudinalPersonality.standard
    assert not self.reloads.called
    levels = [self.tap(230, 550) and self.params["EquinoxPedalLevel"] for _ in range(4)]
    assert levels == [0, 3, 2, 1] and self.reloads.call_count == 4
    assert self.tap(510, 550) and self.params["EquinoxLaunchBoost"] is True and self.reloads.call_count == 5
    assert self.tap(370, 550) and marks.call_count == 1
    assert not self.tap(640, 550) and not self.tap(100, 420) and not self.tap(1500, 300)        # LKAS, the upper row, the road

  def test_blinker_border(self):
    self.sm["carState"].rightBlinker = True
    self.now = 100.05                                                 # early in a blink
    self.draw()
    self.rl.draw_rectangle.reset_mock()
    self.hud.draw_border(N(x=0., y=0., width=2160., height=1080.))
    assert [call.args[:4] for call in self.rl.draw_rectangle.call_args_list] == [(2130, 0, eh.UI_BORDER_SIZE, 1080)]

  def test_map_makes_way_for_the_summary(self):
    self.draw()
    right, bottom = self.hud.map_place
    assert 2070 < right < 2100 and 990 < bottom < 1010
    self.hud.summary = N(shown=True)
    assert self.hud.map_place is None
