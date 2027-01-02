"""Equinox custom: steering that stays on while openpilot is not engaged (FrogPilot 0.9's Always On Lateral, for the pedal Equinox only).

MAIN only pauses the pedal on this car, so steering is on from the first valid CAN message. After CAN was lost it waits for the driver to engage.
The panda allows the torque on its own conditions (get_lateral_allowed in opendbc/safety/lateral.h)."""
from opendbc.car.structs import car
from openpilot.cereal import log

GearShifter = car.CarState.GearShifter

NON_DRIVING_GEARS = (GearShifter.neutral, GearShifter.park, GearShifter.reverse, GearShifter.unknown)


def is_disable_event(event):
  return event.noEntry and (event.softDisable or event.immediateDisable)


class EquinoxAlwaysOnLateral:
  def __init__(self):
    self.active = False
    self.allowed = False
    self.armed = False
    self.can_lost = False
    self.can_valid = False
    self.disarm_pending = False
    self.engaged_prev = False
    self.waiting = False

  def update(self, CS, sm, safety_model, setting_on, pause_speed):
    """pause_speed: m/s, the brake pauses steering below it, except at a stop."""
    if not CS.canValid:
      self.active = self.allowed = self.armed = self.waiting = False
      self.can_lost = self.can_valid
      return

    engaged = sm["carControl"].enabled

    if self.can_lost:
      self.waiting = True
    elif not self.can_valid:
      self.armed = True

    self.can_lost = False
    self.can_valid = True

    if engaged and not self.engaged_prev:
      self.armed = True
    self.engaged_prev = engaged

    self.disarm_pending |= CS.steeringDisengage
    if self.disarm_pending and not engaged:
      self.armed = False
      self.disarm_pending = False

    self.waiting &= not self.armed

    events = list(sm["onroadEvents"]) + list(sm["frogpilotOnroadEvents"].events)

    paused = CS.brakePressed and not CS.standstill and CS.vEgo < pause_speed
    paused |= CS.gearShifter in NON_DRIVING_GEARS
    paused |= any(is_disable_event(event) for event in events)
    paused |= any(event.name == log.OnroadEvent.EventName.tooDistracted for event in sm["onroadEvents"])
    paused |= not sm.alive["selfdriveState"]
    paused |= any(panda.safetyModel == safety_model and panda.safetyRxChecksInvalid for panda in sm["pandaStates"])

    self.active = self.armed and setting_on and not paused
    self.allowed = self.armed and (setting_on or engaged)


def lateral_active(equinox_car_state, openpilot_active):
  """openpilot's own steering also waits for 'allowed', as on FrogPilot 0.9."""
  return (equinox_car_state.equinoxLateralAllowed and openpilot_active) or equinox_car_state.equinoxLateralActive


def is_monitored(equinox_car_state, gear, lockout):
  """Driver monitoring treats steering on its own like being engaged. A lockout stops that steering, which also ends the red alert:
  there is nothing for the driver to disengage, so it would never clear."""
  return equinox_car_state.equinoxLateralAllowed and gear not in NON_DRIVING_GEARS and not lockout
