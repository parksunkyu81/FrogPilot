"""Equinox custom: the three driving profiles of the HUD's TR tile (Traffic / Standard / Relaxed)."""
from types import SimpleNamespace

import pytest

from cereal import car, custom, log
from opendbc.car.gm.values import CAR as GM

from openpilot.frogpilot.controls import frogpilot_card
from openpilot.frogpilot.controls.lib import equinox_auto_traffic
from openpilot.frogpilot.controls.lib import equinox_follow_gap as gap
from openpilot.frogpilot.controls.lib.conditional_experimental_mode import ConditionalExperimentalMode
from openpilot.frogpilot.controls.lib.frogpilot_events import FrogPilotEvents
from openpilot.selfdrive.selfdrived.events import ET, FROGPILOT_EVENTS
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

DT = 0.05
P = log.LongitudinalPersonality
SPEEDS = (20, 40, 60, 80, 100, 120)
MIDDLE = {
  "traffic": (1.00, 1.15, 1.25, 1.28, 1.30, 1.38),
  "standard": (1.13, 1.25, 1.25, 1.28, 1.30, 1.38),
  "relaxed": (1.35, 1.55, 1.60, 1.68, 1.70, 1.75),
}


def step(follow, kph, personality, traffic=False, dist=40., gas=False, brake=False, vrel=0.):
  v = kph / 3.6
  return follow.update(DT, v, personality, True, dist, v + vrel, 0., True, gas, brake, 0., 0., False, traffic)


@pytest.mark.parametrize("profile", MIDDLE)
def test_band_table(profile):
  for kph, want in zip(SPEEDS, MIDDLE[profile], strict=True):
    assert gap.band(kph / 3.6, 1.0, profile)[1] == pytest.approx(want, abs=0.011)


def test_no_profile_goes_under_the_standard_floor():
  for profile in gap.PROFILES:
    for kph in range(0, 200):
      low, mid, high = gap.band(kph / 3.6, gap.SCALE_MIN, profile)
      assert gap.floor_tr(kph / 3.6) - 1e-9 <= low <= mid <= high <= gap.TR_MAX


def test_profile_pick():
  assert set(gap.PROFILES) == {"traffic", "standard", "relaxed"}
  assert gap.gap_profile(P.aggressive) == "standard"
  assert gap.gap_profile(P.standard) == "standard"
  assert gap.gap_profile(P.relaxed) == "relaxed"
  assert gap.gap_profile(P.relaxed, traffic_mode=True) == "traffic"


def test_profile_change_never_jumps():
  follow = gap.EquinoxFollowGap(log=False)
  tr = step(follow, 60, P.relaxed, dist=60.)
  for personality, traffic in ((P.standard, False), (P.relaxed, False), (P.standard, True), (P.standard, False)):
    for _ in range(100):
      new = step(follow, 60, personality, traffic, dist=60.)
      assert -gap.TR_FALL_PER_S * DT - 1e-9 <= new - tr <= gap.TR_RISE_PER_S * DT + 1e-9
      tr = new
    low, _, high = gap.band(60 / 3.6, 1.0, follow.profile)
    assert low <= tr <= high


@pytest.mark.parametrize("personality, traffic, learns", [
  (P.standard, False, True), (P.aggressive, False, True), (P.relaxed, False, False), (P.standard, True, False)])
def test_only_standard_learns(personality, traffic, learns):
  follow = gap.EquinoxFollowGap(log=False)
  for _ in range(100):
    step(follow, 60, personality, traffic)
  step(follow, 60, personality, traffic, gas=True)
  assert (follow.gap_scale < 1.0) == learns
  km, brakes, gas = follow.learner.by_profile[follow.profile]
  assert km > 0. and (brakes, gas) == (0, 1)


@pytest.mark.parametrize("equinox, traffic, detects", [(True, True, True), (True, False, True), (False, True, False), (False, False, True)])
def test_traffic_keeps_the_red_light_detection_on_the_equinox(equinox, traffic, detects):
  planner = SimpleNamespace(lead_relevant=False)
  cem = ConditionalExperimentalMode(planner)
  sm = {
    "frogpilotCarState": SimpleNamespace(trafficModeEnabled=traffic, experimentalModePressCount=0),
    "carState": SimpleNamespace(standstill=False),
    "selfdriveState": SimpleNamespace(enabled=False),
    "modelV2": SimpleNamespace(velocity=SimpleNamespace(t=[0., 2., 4., 6., 8., 10.], x=[15., 8., 0., 0., 0., 0.])),
  }
  toggles = SimpleNamespace(equinox_pedal=equinox, conditional_experimental_mode=False)
  cem.update_override = lambda *args: None
  for _ in range(200):
    cem.update(15., sm, toggles)
  assert cem.stop_light_detected == detects


@pytest.mark.parametrize("no_aggressive, saved, used", [
  (True, 0, 1), (True, 1, 1), (True, 2, 2), (False, 0, 0)])
def test_aggressive_becomes_standard_on_the_pedal_equinox(no_aggressive, saved, used):
  store = {"LongitudinalPersonality": saved}
  params = SimpleNamespace(get=lambda key, return_default: store[key], put_nonblocking=store.__setitem__)
  assert SelfdriveD.read_personality(SimpleNamespace(params=params, no_aggressive=no_aggressive)) == used
  assert store["LongitudinalPersonality"] == used


class FakeParams:
  store: dict = {}

  def __init__(self, return_defaults=False):
    pass

  def get_bool(self, key):
    return self.store.get(key, False)

  def put_bool_nonblocking(self, key, value):
    self.store[key] = value

  put_nonblocking = put_bool_nonblocking


@pytest.fixture(autouse=True)
def no_auto_traffic_state(monkeypatch, tmp_path):
  monkeypatch.setattr(equinox_auto_traffic, "LOG_DIR", str(tmp_path))


def make_card(monkeypatch, fingerprint=GM.CHEVROLET_EQUINOX_CC):
  monkeypatch.setattr(frogpilot_card, "Params", FakeParams)
  monkeypatch.setattr(frogpilot_card, "AlwaysOnLateral", lambda *args: SimpleNamespace(update=lambda *a: None))
  monkeypatch.setattr(frogpilot_card.messaging, "sub_sock", lambda *args: None)
  CP = SimpleNamespace(transmissionType=None, brand="gm", carFingerprint=fingerprint, openpilotLongitudinalControl=True,
                       enableGasInterceptorDEPRECATED=True, safetyConfigs=[SimpleNamespace(safetyModel=0)])
  return frogpilot_card.FrogPilotCard(CP, None, None)


def tap(card, monkeypatch, enabled):
  return update(card, monkeypatch, [custom.FrogPilotUIEvent.new_message(equinoxTrafficMode=enabled)]).trafficModeEnabled


def update(card, monkeypatch, events=(), personality=P.standard):
  monkeypatch.setattr(frogpilot_card.messaging, "drain_sock", lambda sock: [SimpleNamespace(frogpilotUIEvent=e) for e in events])
  toggles = SimpleNamespace(distance_button_function=0, distance_long_button_function=0, distance_very_long_button_function=0,
                            lkas_button_function=0)
  CS = SimpleNamespace(buttonEvents=[], brakePressed=False, gasPressed=False, canValid=True, gearShifter=None, standstill=False, vEgo=0.)
  FPCS = SimpleNamespace(distancePressed=False, speedSensorsDisagree=False, pauseLongitudinal=False, equinoxFuelCounter=0, equinoxFuelCut=False,
                         equinoxDpfRegen=0, equinoxDpfSoot=0)
  sm = {"pandaStates": [], "frogpilotPlan": custom.FrogPilotPlan.new_message(equinoxLeadDistance=8.),
        "selfdriveState": log.SelfdriveState.new_message(personality=personality)}
  return card.update(CS, FPCS, sm, toggles)


def test_traffic_is_saved(monkeypatch):
  monkeypatch.setattr(FakeParams, "store", {})
  card = make_card(monkeypatch)
  assert not card.traffic_mode_enabled
  assert tap(card, monkeypatch, True)
  assert make_card(monkeypatch).traffic_mode_enabled          # the next drive
  # the steering wheel button changes the same, saved state
  card.handle_button_event(6, {"carControl": SimpleNamespace(longActive=True)}, None)
  assert not make_card(monkeypatch).traffic_mode_enabled


def test_other_cars_do_not_save_traffic(monkeypatch):
  monkeypatch.setattr(FakeParams, "store", {"EquinoxTrafficMode": True})
  card = make_card(monkeypatch, fingerprint="OTHER")
  assert not card.traffic_mode_enabled
  assert not tap(card, monkeypatch, True)


def test_the_card_does_what_the_jam_says(monkeypatch):
  monkeypatch.setattr(FakeParams, "store", {})
  card = make_card(monkeypatch)
  auto = card.equinox_auto_traffic
  assert not update(card, monkeypatch).trafficModeEnabled

  monkeypatch.setattr(auto, "jammed", lambda: True)
  auto.kph.extend([5.] * equinox_auto_traffic.ON_S)
  auto.sampled_at = None
  on = update(card, monkeypatch)
  assert on.trafficModeEnabled and on.equinoxTrafficAuto == equinox_auto_traffic.JAM and FakeParams.store["EquinoxTrafficMode"]

  # by hand: the tile was on Relaxed only on the way, so Standard comes back
  assert not tap(card, monkeypatch, False)
  update(card, monkeypatch, personality=P.relaxed)
  assert tap(card, monkeypatch, True) and card.equinox_auto_traffic.reason == equinox_auto_traffic.DRIVER
  auto.armed = True
  auto.kph.extend([60.] * equinox_auto_traffic.ON_S)
  auto.sampled_at = None
  off = update(card, monkeypatch, personality=P.relaxed)
  assert not off.trafficModeEnabled and off.equinoxTrafficAuto == equinox_auto_traffic.CLEAR
  assert FakeParams.store == {"EquinoxTrafficMode": False, "LongitudinalPersonality": P.standard}


def test_other_cars_have_no_auto_traffic(monkeypatch):
  monkeypatch.setattr(FakeParams, "store", {})
  assert make_card(monkeypatch, fingerprint="OTHER").equinox_auto_traffic is None


@pytest.mark.parametrize("reason", list(equinox_auto_traffic.NOTICES))
def test_the_notice_is_silent(reason):
  name = custom.FrogPilotOnroadEvent.EventName.equinoxTrafficAuto
  sm = {"frogpilotCarState": custom.FrogPilotCarState.new_message(equinoxTrafficAuto=reason)}
  alert = FROGPILOT_EVENTS[name][ET.PERMANENT](None, None, sm, True, 0, P.standard, None)
  assert (alert.alert_text_1, alert.alert_text_2) == equinox_auto_traffic.notice(reason)
  assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.none


def test_which_notice():
  """Silent when it changed by itself, the usual one after a tap"""
  E = custom.FrogPilotOnroadEvent.EventName
  planner = SimpleNamespace(frogpilot_vcruise=SimpleNamespace(forcing_stop=False, slc=SimpleNamespace(speed_limit_changed_timer=0)),
                            frogpilot_following=SimpleNamespace(equinox_launch=SimpleNamespace(standstill_go=False, shadow=SimpleNamespace(would_go=False))),
                            lead_one=SimpleNamespace(status=False, modelProb=0., dRel=0., vLead=0.), lead_relevant=True,
                            params=SimpleNamespace(get=lambda key: None))
  toggles = SimpleNamespace(current_holiday_theme="stock", equinox_lane_change=False, equinox_pedal=True, lead_departing_alert=False, nnff=False,
                            random_events=False, speed_limit_changed_alert=False)
  tracker = FrogPilotEvents(planner, None)
  told = []
  for traffic, reason in ((False, 0), (True, equinox_auto_traffic.JAM), (True, equinox_auto_traffic.JAM), (False, equinox_auto_traffic.CLEAR),
                          (True, 0), (False, 0), (False, 0)):
    tracker.update(False, {
      "carControl": car.CarControl.new_message(),
      "carState": car.CarState.new_message(gearShifter="drive"),
      "controlsState": log.ControlsState.new_message(),
      "frogpilotCarState": custom.FrogPilotCarState.new_message(trafficModeEnabled=traffic, equinoxTrafficAuto=reason),
      "frogpilotModelV2": custom.FrogPilotModelDataV2.new_message(),
      "frogpilotSelfdriveState": custom.FrogPilotSelfdriveState.new_message(),
      "selfdriveState": log.SelfdriveState.new_message(),
    }, toggles)
    told.append([e for e in tracker.events.names if e in (E.equinoxTrafficAuto, E.trafficModeActive, E.trafficModeInactive)])
  assert told == [[], [E.equinoxTrafficAuto], [], [E.equinoxTrafficAuto], [E.trafficModeActive], [E.trafficModeInactive], []]
