import types
import wave

import pytest

from cereal import car, custom, log

from opendbc.car.can_definitions import CanData
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.selfdrived.events import ET, FROGPILOT_EVENTS, FrogPilotEventName
from openpilot.selfdrive.ui.soundd import EQUINOX_VOICES, SAMPLE_RATE, sound_list

from openpilot.frogpilot.controls.lib.equinox_dpf import (LOST_TIME, OFF, REGENERATING, SOOT_SETTLE_TIME, UNKNOWN,
                                                          EquinoxDpf, query_soot, valid_soot)
from openpilot.frogpilot.controls.lib.frogpilot_events import FrogPilotEvents


def run(dpf, start, seconds, regen, soot=0):
  states = []
  for i in range(int(seconds * 100)):
    dpf.update(start + i / 100, regen, soot)
    states.append(dpf.state)
  return states


def test_regeneration_start_time_and_end():
  dpf = EquinoxDpf()
  run(dpf, 0, 5, OFF, soot=94)
  assert (dpf.state, dpf.soot, dpf.regen_time) == (OFF, 94, 0)
  run(dpf, 5, 180, REGENERATING, soot=95)
  assert (dpf.state, dpf.soot) == (REGENERATING, 0)
  assert dpf.regen_time == pytest.approx(180, abs=0.1)
  run(dpf, 185, 2, OFF)
  assert (dpf.state, dpf.soot, dpf.regen_time) == (OFF, 0, 0)


def test_old_value_after_the_end_is_not_shown():
  dpf = EquinoxDpf()
  run(dpf, 0, 5, OFF)
  run(dpf, 5, 60, REGENERATING)
  run(dpf, 65, 180, OFF, soot=90)
  assert dpf.soot == 0
  run(dpf, 65 + SOOT_SETTLE_TIME, 5, OFF, soot=54)
  assert dpf.soot == 54


def test_short_flicker_changes_nothing():
  dpf = EquinoxDpf()
  run(dpf, 0, 5, OFF)
  assert set(run(dpf, 5, 0.9, REGENERATING)) == {OFF}
  assert set(run(dpf, 6, 5, OFF)) == {OFF}


def test_a_gap_keeps_the_state_a_long_one_does_not():
  dpf = EquinoxDpf()
  run(dpf, 0, 5, OFF)
  run(dpf, 5, 60, REGENERATING)
  assert set(run(dpf, 65, LOST_TIME - 1, UNKNOWN)) == {REGENERATING}
  run(dpf, 74, 5, REGENERATING)
  assert dpf.regen_time == pytest.approx(74, abs=0.1)
  run(dpf, 79, LOST_TIME + 1, UNKNOWN)
  assert (dpf.state, dpf.regen_time) == (UNKNOWN, 0)


def test_drive_total_adds_up_and_outlives_the_end():
  dpf = EquinoxDpf()
  run(dpf, 0, 5, OFF)
  assert dpf.trip_time == 0
  run(dpf, 5, 60, REGENERATING)
  assert dpf.trip_time == pytest.approx(60, abs=0.1)
  run(dpf, 65, 30, OFF)
  assert dpf.trip_time == pytest.approx(61, abs=0.1)  # the second it takes to believe the end
  run(dpf, 95, 40, REGENERATING)
  assert (dpf.regen_time, dpf.trip_time) == (pytest.approx(40, abs=0.1), pytest.approx(101, abs=0.1))
  run(dpf, 135, LOST_TIME + 1, UNKNOWN)
  assert (dpf.state, dpf.trip_time) == (UNKNOWN, pytest.approx(101 + LOST_TIME, abs=0.1))


def test_valid_soot():
  assert [valid_soot(v) for v in (0, 45, 100, 101, 255)] == [1, 45, 100, 0, 0]


class FakeBus:
  def __init__(self, *answers):
    self.answers = list(answers)
    self.sent = []
    self.pending = []

  def can_send(self, msgs):
    self.sent += msgs
    if self.answers:
      answer = self.answers.pop(0)
      if answer:
        self.pending.append([CanData(0x7E8, bytes.fromhex(answer), 0)])

  def can_recv(self, wait_for_one=False):
    pending, self.pending = self.pending, []
    return pending


def test_question_and_answer():
  bus = FakeBus("0462336a2d000000")
  assert query_soot(bus.can_recv, bus.can_send) == 45
  assert [(m.address, bytes(m.dat).hex(), m.src) for m in bus.sent] == [(0x7E0, "0322336a00000000", 0)]


def test_second_attempt_and_no_answer():
  bus = FakeBus(None, "0462336a20000000")
  assert query_soot(bus.can_recv, bus.can_send) == 32
  bus = FakeBus()
  assert query_soot(bus.can_recv, bus.can_send) == 0
  assert len(bus.sent) == 3


def test_refusal_and_error_give_nothing():
  bus = FakeBus("037f223100000000", "037f227800000000", "037f223100000000")
  assert query_soot(bus.can_recv, bus.can_send) == 0

  def broken(wait_for_one=False):
    raise RuntimeError
  assert query_soot(broken, bus.can_send) == 0


def spoken(states, rpm=950):
  planner = types.SimpleNamespace(frogpilot_vcruise=types.SimpleNamespace(forcing_stop=False, slc=types.SimpleNamespace(speed_limit_changed_timer=0)),
                                  frogpilot_following=types.SimpleNamespace(equinox_launch=types.SimpleNamespace(standstill_go=False, shadow=types.SimpleNamespace(would_go=False))),
                                  lead_one=types.SimpleNamespace(status=False, modelProb=0., dRel=0., vLead=0.), lead_relevant=True,
                                  params=types.SimpleNamespace(get=lambda key: None))
  toggles = types.SimpleNamespace(current_holiday_theme="stock", equinox_lane_change=False, equinox_pedal=True, lead_departing_alert=False, nnff=False,
                                  random_events=False, speed_limit_changed_alert=False)
  tracker = FrogPilotEvents(planner, None)
  heard = []
  for state in states:
    tracker.update(False, {
      "carControl": car.CarControl.new_message(),
      "carState": car.CarState.new_message(gearShifter="park", standstill=True),
      "frogpilotCarState": custom.FrogPilotCarState.new_message(equinoxDpfRegen=state, equinoxEngineRpm=rpm),
      "frogpilotModelV2": custom.FrogPilotModelDataV2.new_message(),
      "frogpilotSelfdriveState": custom.FrogPilotSelfdriveState.new_message(),
      "selfdriveState": log.SelfdriveState.new_message(),
    }, toggles)
    heard += [event for event in tracker.events.names if event in (FrogPilotEventName.equinoxDpfStart, FrogPilotEventName.equinoxDpfEnd)]
  return heard


def test_voices_once_at_the_start_and_the_end():
  second = round(1 / DT_MDL)
  start, end = FrogPilotEventName.equinoxDpfStart, FrogPilotEventName.equinoxDpfEnd
  assert spoken([OFF] * second + [REGENERATING] * second + [OFF] * second) == [start, end]
  assert spoken([UNKNOWN] * second + [OFF] * second) == []
  # Already regenerating when first seen: only its end
  assert spoken([UNKNOWN] * second + [REGENERATING] * second) == []
  assert spoken([UNKNOWN] + [REGENERATING] * second + [OFF] * second) == [end]
  # The engine was switched off: it is not over
  assert spoken([REGENERATING] * second + [OFF] * second, rpm=0) == []
  assert spoken([REGENERATING] * second + [UNKNOWN] * second) == []


def test_voice_files_and_alerts():
  for event in (FrogPilotEventName.equinoxDpfStart, FrogPilotEventName.equinoxDpfEnd):
    alert = FROGPILOT_EVENTS[event][ET.PERMANENT]
    assert alert.audible_alert in EQUINOX_VOICES
    with wave.open(f"{BASEDIR}/selfdrive/assets/sounds/{sound_list[alert.audible_alert][0]}") as f:
      assert (f.getnchannels(), f.getsampwidth(), f.getframerate()) == (1, 2, SAMPLE_RATE)
      assert f.getnframes() / SAMPLE_RATE < alert.duration * 0.01
