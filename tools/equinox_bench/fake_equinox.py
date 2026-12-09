#!/usr/bin/env python3
"""
Equinox bench mode, step 1: a virtual Chevrolet Equinox (comma pedal) for testing at home.

Run it only through bench.sh, with openpilot started with NOBOARD=1 (no pandad).
It stands in for pandad and the car:
  - publishes the Equinox powertrain CAN (bus 0), the camera bus (2) and the loopback of
    openpilot's own messages (128), plus pandaStates (ignition on) and peripheralState
  - reads the comma pedal command (GAS_COMMAND) from sendcan and moves a simple vehicle model
  - keeps the real panda silent (it sends nothing to any bus) and runs its fan from deviceState
  - quits if the real panda sees ignition, so it is never left running in a car that is on

Keys (in this window):
  s SET   r RES   c CANCEL   m MAIN (on = pedal paused, off = pedal works)
  b brake on/off   B brake for 2 s   g driver gas on/off
  k distance button (short)   l distance button held 1.2 s (long press = Experimental Mode on/off;
    press it once after engaging: the parked camera looks like a red light to Conditional Experimental Mode)
  w / x  speed +5 / -5 km/h (to get rolling; the pedal stays off below 1 km/h)
  d gear D/P   , / .  left / right blinker   q quit
"""
import csv
import math
import os
import select
import sys
import termios
import time
import tty

import numpy as np

import cereal.messaging as messaging
from cereal import car as car_capnp, log
from opendbc.can import CANPacker, CANParser
from opendbc.car.structs import CarParams
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.selfdrive.pandad.pandad_api_impl import can_list_to_can_capnp

DBC = "gm_global_a_powertrain_generated"
DT = 0.01  # 100 Hz

# vehicle model, matching carcontroller's pedal = offset(v) + 0.6 * accel, so a pedal at the
# offset holds speed and pedal 0 coasts at -offset/0.6 (about -0.13 to -0.30 m/s^2)
PEDAL_OFFSET_BP = [0., 3., 6., 20., 30.]
PEDAL_OFFSET_V = [0.08, 0.12, 0.14, 0.16, 0.18]
PEDAL_GAIN = 0.6
DRIVER_GAS_ACCEL = 1.5
BRAKE_ACCEL = -3.0
BUTTON_HOLD_S = 0.3

GEAR_D, GEAR_P = 4, 1
BTN_NONE, BTN_RES, BTN_SET, BTN_MAIN, BTN_CANCEL = 1, 2, 3, 5, 6

LOG_PATH = "/data/equinox_bench/bench_log.csv"


class VirtualEquinox:
  def __init__(self):
    self.v = 0.  # m/s
    self.a = 0.
    self.gear = GEAR_D
    self.main_on = False  # MAIN on = pedal paused on this car
    self.brake = False
    self.brake_until = 0.
    self.gas = False
    self.blinker = 0  # 1 left, 2 right
    self.button = BTN_NONE
    self.button_until = 0.
    self.distance_until = 0.
    self.pedal = 0.
    self.pedal_enabled = False

  def press(self, button, now):
    self.button = button
    self.button_until = now + BUTTON_HOLD_S

  def braking(self, now):
    return self.brake or now < self.brake_until

  def step(self, now):
    if now >= self.button_until:
      self.button = BTN_NONE

    if self.gear != GEAR_D:
      self.v, self.a = 0., 0.
      return

    offset = float(np.interp(self.v, PEDAL_OFFSET_BP, PEDAL_OFFSET_V))
    a = (self.pedal - offset) / PEDAL_GAIN
    if self.gas:
      a = max(a, DRIVER_GAS_ACCEL)
    if self.braking(now):
      a = BRAKE_ACCEL
    self.v = max(self.v + a * DT, 0.)
    self.a = a if self.v > 0. else 0.


class FakePanda:
  """The real panda, kept silent; only the fan and the ignition guard are used."""
  def __init__(self):
    self.p = None
    try:
      from panda import Panda
      self.p = Panda()
      self.p.set_safety_mode(CarParams.SafetyModel.silent)
      self.p.send_heartbeat(engaged=False)
    except Exception as e:
      print(f"!! real panda not reachable ({e}); the fan will NOT run, keep sessions short", flush=True)

  def ignition_on(self):
    if self.p is None:
      return False
    h = self.p.health()
    return bool(h["ignition_line"] or h["ignition_can"])

  def keepalive(self, fan_percent):
    if self.p is None:
      return
    self.p.send_heartbeat(engaged=False)
    self.p.set_fan_power(fan_percent)

  def fan_rpm(self):
    if self.p is None:
      return 0
    try:
      return self.p.get_fan_rpm()
    except Exception:
      return 0


def main():
  panda = FakePanda()
  if panda.ignition_on():
    print("!! the real panda sees ignition ON: this is a running car. Bench mode refuses to start.")
    sys.exit(1)

  params = Params()
  packer = CANPacker(DBC)
  sendcan_parser = CANParser(DBC, [("GAS_COMMAND", math.nan)], 0)
  pm = messaging.PubMaster(['can', 'pandaStates', 'peripheralState'])
  sm = messaging.SubMaster(['carParams', 'deviceState', 'selfdriveState', 'carState', 'carControl',
                            'frogpilotCarState'])
  sendcan_sock = messaging.sub_sock('sendcan', conflate=False)

  car = VirtualEquinox()
  obd_multiplexing = False
  car_params = None
  frame = 0
  fan_percent = 0
  log_f = open(LOG_PATH, "w", newline="")
  log_w = csv.writer(log_f)
  log_w.writerow(["t", "v_kph", "a", "pedal", "gear", "main_on", "brake", "gas", "button",
                  "enabled", "active", "state", "v_cruise", "lat_active", "long_active", "alert"])
  t0 = time.monotonic()

  fd = sys.stdin.fileno()
  old_term = termios.tcgetattr(fd)
  tty.setcbreak(fd)
  rk = Ratekeeper(1. / DT, print_delay_threshold=None)
  print(__doc__.split("Keys")[1], flush=True)
  try:
    while True:
      now = time.monotonic()

      # *** keys ***
      while select.select([sys.stdin], [], [], 0)[0]:
        k = sys.stdin.read(1)
        if k == 'q':
          return
        elif k == 's':
          car.press(BTN_SET, now)
        elif k == 'r':
          car.press(BTN_RES, now)
        elif k == 'c':
          car.press(BTN_CANCEL, now)
        elif k == 'k':
          car.distance_until = now + 0.2
        elif k == 'l':
          car.distance_until = now + 1.2
        elif k == 'm':
          car.press(BTN_MAIN, now)
          car.main_on = not car.main_on
        elif k == 'b':
          car.brake = not car.brake
        elif k == 'B':
          car.brake_until = now + 2.
        elif k == 'g':
          car.gas = not car.gas
        elif k == 'w':
          car.v += 5. / 3.6
        elif k == 'x':
          car.v = max(car.v - 5. / 3.6, 0.)
        elif k == 'd':
          car.gear = GEAR_P if car.gear == GEAR_D else GEAR_D
        elif k == ',':
          car.blinker = 0 if car.blinker == 1 else 1
        elif k == '.':
          car.blinker = 0 if car.blinker == 2 else 2

      # *** openpilot -> car: comma pedal command, echoed back as loopback ***
      loopback = []
      for m in messaging.drain_sock(sendcan_sock):
        frames = [(c.address, bytes(c.dat), c.src) for c in m.sendcan]
        sendcan_parser.update([(m.logMonoTime, frames)])
        loopback += [(addr, dat, src + 128) for addr, dat, src in frames]
      cmd = sendcan_parser.vl["GAS_COMMAND"]
      car.pedal_enabled = bool(cmd["ENABLE"])
      car.pedal = float(np.clip(cmd["GAS_COMMAND"] / 255., 0., 1.)) if car.pedal_enabled else 0.

      car.step(now)
      sm.update(0)

      # *** car -> openpilot: powertrain CAN ***
      kph = car.v * 3.6
      braking = car.braking(now)
      gas_sensor = 60. if car.gas else 0.
      msgs = [
        packer.make_can_msg("EBCMWheelSpdFront", 0, {"FLWheelSpd": kph, "FRWheelSpd": kph}),
        packer.make_can_msg("EBCMWheelSpdRear", 0, {"RLWheelSpd": kph, "RRWheelSpd": kph, "RLWheelDir": 1, "RRWheelDir": 1}),
        packer.make_can_msg("ECMPRDNL2", 0, {"PRNDL2": car.gear, "ManualMode": 0}),
        packer.make_can_msg("ECMAcceleratorPos", 0, {"BrakePedalPos": 40 if braking else 0}),
        packer.make_can_msg("ECMEngineStatus", 0, {"BrakePressed": int(braking), "CruiseMainOn": int(car.main_on)}),
        packer.make_can_msg("AcceleratorPedal2", 0, {"AcceleratorPedal2": 0, "CruiseState": 0}),
        packer.make_can_msg("GAS_SENSOR", 0, {"INTERCEPTOR_GAS": gas_sensor, "INTERCEPTOR_GAS2": gas_sensor,
                                              "STATE": 0, "COUNTER_PEDAL": frame & 0xF}),
        packer.make_can_msg("ASCMSteeringButton", 0, {"ACCButtons": car.button, "DistanceButton": int(now < car.distance_until),
                                                      "RollingCounter": (frame // 4) & 0x3}),
        packer.make_can_msg("PSCMStatus", 0, {"LKADriverAppldTrq": 0, "LKATorqueDelivered": 0,
                                              "LKATorqueDeliveredStatus": int(sm['carControl'].latActive)}),
        packer.make_can_msg("PSCMSteeringAngle", 0, {"SteeringWheelAngle": 0, "SteeringWheelRate": 0}),
        packer.make_can_msg("BCMDoorBeltStatus", 0, {"LeftSeatBelt": 1}),
        packer.make_can_msg("BCMTurnSignals", 0, {"TurnSignals": car.blinker}),
        packer.make_can_msg("BCMGeneralPlatformStatus", 0, {"ParkBrakeSwActive": 0}),
        packer.make_can_msg("ESPStatus", 0, {"TractionControlOn": 1}),
        packer.make_can_msg("EBCMFrictionBrakeStatus", 0, {"FrictionBrakeUnavailable": 0}),
        packer.make_can_msg("ECMCruiseControl", 0, {"CruiseActive": 0, "CruiseSetSpeed": 0}),
        packer.make_can_msg("SportMode", 0, {"SportMode": 0}),
        # camera bus: the stock camera's own steering message and AEB status
        packer.make_can_msg("ASCMLKASteeringCmd", 2, {"RollingCounter": (frame // 2) & 0x3}),
        packer.make_can_msg("AEBCmd", 2, {"AEBCmdActive": 0}),
      ]
      pm.send('can', can_list_to_can_capnp(msgs + loopback))

      # *** OBD multiplexing handshake card waits for during fingerprinting ***
      if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
        obd_multiplexing = not obd_multiplexing
        params.put_bool("ObdMultiplexingChanged", True)

      # *** pandaStates 10 Hz: what pandad would report from a panda running the car's safety ***
      if frame % 100 == 0:
        log_f.flush()
        # carParams is published rarely; card writes the same CarParams to params at startup
        cp_bytes = params.get("CarParams")
        if cp_bytes:
          with car_capnp.CarParams.from_bytes(cp_bytes) as cp_reader:
            car_params = cp_reader.as_builder()
      if frame % 10 == 0:
        cp = car_params
        dat = messaging.new_message('pandaStates', 1)
        dat.valid = True
        ps = dat.pandaStates[0]
        ps.ignitionLine = True
        ps.pandaType = log.PandaState.PandaType.dos
        ps.harnessStatus = log.PandaState.HarnessStatus.normal
        ps.voltage = 12000
        ps.controlsAllowed = True  # step 1: no panda safety emulation yet (step 2: libsafety)
        if cp is not None and len(cp.safetyConfigs):
          ps.safetyModel = cp.safetyConfigs[0].safetyModel
          ps.safetyParam = cp.safetyConfigs[0].safetyParam
          ps.alternativeExperience = cp.alternativeExperience
        else:
          ps.safetyModel = CarParams.SafetyModel.silent
        pm.send('pandaStates', dat)

      # *** peripheralState 2 Hz, real fan, ignition guard ***
      if frame % 50 == 0:
        if sm.seen['deviceState']:
          fan_percent = sm['deviceState'].fanSpeedPercentDesired
        panda.keepalive(fan_percent)
        dat = messaging.new_message('peripheralState')
        dat.valid = True
        dat.peripheralState.pandaType = log.PandaState.PandaType.dos
        dat.peripheralState.voltage = 12000
        dat.peripheralState.fanSpeedRpm = panda.fan_rpm()
        pm.send('peripheralState', dat)
        if panda.ignition_on():
          print("\n!! real ignition detected: stopping bench mode", flush=True)
          return

      # *** status line 5 Hz, CSV 10 Hz ***
      ss = sm['selfdriveState']
      cs = sm['carState']
      alert = f"{ss.alertText1} {ss.alertText2}".strip()
      if frame % 10 == 0:
        log_w.writerow([f"{now - t0:.2f}", f"{kph:.2f}", f"{car.a:.3f}", f"{car.pedal:.3f}", car.gear, int(car.main_on),
                        int(braking), int(car.gas), car.button, int(ss.enabled), int(ss.active), str(ss.state),
                        f"{cs.vCruise:.0f}", int(sm['carControl'].latActive), int(sm['carControl'].longActive), alert])
      if frame % 20 == 0:
        line = (f"{kph:5.1f}km/h {'D' if car.gear == GEAR_D else 'P'} | MAIN {'ON(pause)' if car.main_on else 'off'} | "
                f"{'BRAKE ' if braking else ''}{'GAS ' if car.gas else ''}| "
                f"{'ENGAGED' if ss.enabled else 'off'}{'/active' if ss.active else ''} set {cs.vCruise:3.0f} | "
                f"lat {int(sm['carControl'].latActive)} long {int(sm['carControl'].longActive)} | "
                f"pedal {car.pedal:.3f} a {car.a:+.2f} | {alert[:40]}")
        sys.stdout.write("\r" + line.ljust(150)[:150])
        sys.stdout.flush()

      frame += 1
      rk.keep_time()
  finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
    log_f.close()
    print("\nbench car stopped", flush=True)


if __name__ == "__main__":
  main()
