"""No alarm for shifting out of D to park the Equinox. openpilot still disengages, and the alarm stays on the move and on other cars."""
import pytest

from cereal import car, log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME, StateMachine

Audible = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState

ALARMS = (Audible.warningSoft, Audible.warningImmediate)
EQUINOX = "CHEVROLET_EQUINOX_CC"
N, R = (EventName.wrongGear,), (EventName.wrongGear, EventName.reverseGear)


def shift(gears, kph, fingerprint=EQUINOX, also=()):
  """gears: the events of each stretch of 0.5 s, from D engaged. What selfdrived shows on every frame, and its state."""
  CP, CS = car.CarParams.new_message(carFingerprint=fingerprint), car.CarState.new_message()
  events, frogpilot_events, machine, manager = Events(), Events(frogpilot=True), StateMachine(), AlertManager()
  machine.state = State.enabled
  speeds = kph if isinstance(kph, list) else [kph] * len(gears)
  shown = []
  for frame in range(50 * len(gears)):
    CS.vEgo = speeds[frame // 50] / 3.6
    events.clear()
    for e in (*gears[frame // 50], *also):
      events.add(e)
    machine.update(events, frogpilot_events, False)
    alerts = events.create_alerts(machine.current_alert_types, [CP, CS, {}, True, machine.soft_disable_timer, None])
    manager.add_many(frame, alerts)
    manager.process_alerts(frame, set())
    a = manager.current_alert
    shown.append((a.audible_alert, a.alert_text_1, machine.state))
  return shown


def sounds(shown):
  out = []
  for sound, _, _ in shown:
    if sound != Audible.none and (not out or out[-1] != sound):
      out.append(sound)
  return out


@pytest.mark.parametrize("kph", [0., .2, 1.4])
def test_reverse_to_park(kph):
  shown = shift([N, R, R, R], kph)
  assert sounds(shown) == [Audible.disengage]              # one short chime, not one more for N
  assert not any("TAKE CONTROL" in text or "disengage" in text for _, text, _ in shown)
  assert shown[50][2] == State.disabled                    # on the first frame of R, as before
  assert shown[-1][1] == "Reverse\nGear"                   # the screen in R stays


def test_park():
  shown = shift([N] * 8, 0.)
  assert sounds(shown) == [] and all(text == "" for _, text, _ in shown)
  states = [state for _, _, state in shown]
  assert states[0] == State.softDisabling and states[-1] == State.disabled
  assert abs(states.index(State.disabled) - SOFT_DISABLE_TIME * 100) <= 1


@pytest.mark.parametrize("kph, fingerprint", [(2.5, EQUINOX), (30., EQUINOX), (0., "CHEVROLET_VOLT")])
def test_alarm_stays(kph, fingerprint):
  assert sounds(shift([N], kph, fingerprint)) == [Audible.warningSoft]
  shown = shift([R], kph, fingerprint)
  assert sounds(shown) == [Audible.warningImmediate] and shown[0][1:] == ("TAKE CONTROL IMMEDIATELY", State.disabled)


def test_alarm_when_it_rolls_in_neutral():
  shown = shift([N, N], [0., 5.])
  assert sounds(shown[:50]) == [] and sounds(shown[51:]) == [Audible.warningSoft]


def test_other_reasons_are_heard():
  shown = shift([N], 0., also=(EventName.accFaulted,))
  assert sounds(shown) == [Audible.warningImmediate]
