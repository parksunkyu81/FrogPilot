"""Equinox custom: the four driving profiles of the HUD's TR tile (Traffic / Aggressive / Standard / Relaxed)."""
from types import SimpleNamespace

import pytest

from cereal import custom, log
from opendbc.car.gm.values import CAR as GM

from openpilot.frogpilot.controls import frogpilot_card
from openpilot.frogpilot.controls.lib import equinox_follow_gap as gap
from openpilot.frogpilot.controls.lib.conditional_experimental_mode import ConditionalExperimentalMode

DT = 0.05
P = log.LongitudinalPersonality
SPEEDS = (20, 40, 60, 80, 100, 120)
MIDDLE = {
  "traffic": (1.00, 1.15, 1.25, 1.28, 1.30, 1.38),
  "aggressive": (1.00, 1.10, 1.10, 1.15, 1.20, 1.30),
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
  assert gap.gap_profile(P.aggressive) == "aggressive"
  assert gap.gap_profile(P.standard) == "standard"
  assert gap.gap_profile(P.relaxed) == "relaxed"
  assert gap.gap_profile(P.relaxed, traffic_mode=True) == "traffic"
  assert gap.gap_profile(P.relaxed, ai=True) == "ai"
  assert gap.gap_profile(P.relaxed, traffic_mode=True, ai=True) == "traffic"


def test_profile_change_never_jumps():
  follow = gap.EquinoxFollowGap(log=False)
  tr = step(follow, 60, P.relaxed, dist=60.)
  for personality, traffic in ((P.aggressive, False), (P.relaxed, False), (P.standard, True), (P.standard, False)):
    for _ in range(100):
      new = step(follow, 60, personality, traffic, dist=60.)
      assert -gap.TR_FALL_PER_S * DT - 1e-9 <= new - tr <= gap.TR_RISE_PER_S * DT + 1e-9
      tr = new
    low, _, high = gap.band(60 / 3.6, 1.0, follow.profile)
    assert low <= tr <= high


@pytest.mark.parametrize("personality, traffic, learns", [
  (P.standard, False, True), (P.aggressive, False, False), (P.relaxed, False, False), (P.standard, True, False)])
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


class FakeParams:
  store: dict = {}

  def __init__(self, return_defaults=False):
    pass

  def get_bool(self, key):
    return self.store.get(key, False)

  def put_bool_nonblocking(self, key, value):
    self.store[key] = value


def make_card(monkeypatch, car=GM.CHEVROLET_EQUINOX_CC):
  monkeypatch.setattr(frogpilot_card, "Params", FakeParams)
  monkeypatch.setattr(frogpilot_card, "AlwaysOnLateral", lambda *args: SimpleNamespace(update=lambda *a: None))
  monkeypatch.setattr(frogpilot_card.messaging, "sub_sock", lambda *args: None)
  CP = SimpleNamespace(transmissionType=None, brand="gm", carFingerprint=car, openpilotLongitudinalControl=True,
                       enableGasInterceptorDEPRECATED=True, safetyConfigs=[SimpleNamespace(safetyModel=0)])
  return frogpilot_card.FrogPilotCard(CP, None, None)


def tap(card, monkeypatch, enabled, tile="equinoxTrafficMode", mode=3):
  event = custom.FrogPilotUIEvent.new_message(**{tile: enabled})
  monkeypatch.setattr(frogpilot_card.messaging, "drain_sock", lambda sock: [SimpleNamespace(frogpilotUIEvent=event)])
  toggles = SimpleNamespace(distance_button_function=0, distance_long_button_function=0, distance_very_long_button_function=0,
                            lkas_button_function=0, equinox_ai_gap_mode=mode)
  CS = SimpleNamespace(buttonEvents=[], brakePressed=False, gasPressed=False, canValid=True, gearShifter=None, standstill=False, vEgo=0.)
  FPCS = SimpleNamespace(distancePressed=False, speedSensorsDisagree=False, pauseLongitudinal=False)
  FPCS = card.update(CS, FPCS, {"pandaStates": []}, toggles)
  return FPCS.trafficModeEnabled if tile == "equinoxTrafficMode" else FPCS.equinoxAiGap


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
  card = make_card(monkeypatch, car="OTHER")
  assert not card.traffic_mode_enabled
  assert not tap(card, monkeypatch, True)


def test_ai_is_saved_and_takes_turns_with_traffic(monkeypatch):
  monkeypatch.setattr(FakeParams, "store", {})
  card = make_card(monkeypatch)
  assert tap(card, monkeypatch, True, "equinoxAiGap")
  assert make_card(monkeypatch).ai_gap_enabled                # the next drive
  assert tap(card, monkeypatch, True)                         # Traffic turns AI off ...
  assert not card.ai_gap_enabled and not FakeParams.store["EquinoxAiGap"]
  assert tap(card, monkeypatch, True, "equinoxAiGap")         # ... and AI turns Traffic off
  assert not card.traffic_mode_enabled and not FakeParams.store["EquinoxTrafficMode"]
  # the distance button steps the personality, so it leaves AI
  card.handle_button_event(1, {"carControl": SimpleNamespace(longActive=True)}, None)
  assert not card.ai_gap_enabled


def test_ai_needs_its_mode_and_this_car(monkeypatch):
  monkeypatch.setattr(FakeParams, "store", {"EquinoxAiGap": True})
  assert not tap(make_card(monkeypatch), monkeypatch, True, "equinoxAiGap", mode=1)
  assert not tap(make_card(monkeypatch, car="OTHER"), monkeypatch, True, "equinoxAiGap")
