from types import SimpleNamespace

import pytest

from openpilot.frogpilot.controls.lib import equinox_lane_centre as lc

KPH = 1. / 3.6
FAST = 80. * KPH


def frame(offset=.14, curvature=0., prob=.9, width=3.1, prob_right=None):
  """The lane lines as the camera sees them, y right positive: a car left of the middle has the middle on its right."""
  lines = [SimpleNamespace(y=[y]) for y in (offset - 1.5 * width, offset - .5 * width, offset + .5 * width, offset + 1.5 * width)]
  return SimpleNamespace(laneLines=lines, laneLineProbs=[prob, prob, prob if prob_right is None else prob_right, prob],
                         action=SimpleNamespace(desiredCurvature=curvature))


class Car:
  """controlsd's 100 Hz steps with a model frame on every fifth."""
  def __init__(self, mode=lc.HALF, lens=0.):
    self.c, self.mode, self.lens, self.n = lc.EquinoxLaneCentre(), mode, lens, 0

  def run(self, seconds, model=None, v=FAST, lat=True, hand=False, signal=False, alive=True):
    out = 0.
    for _ in range(round(seconds * 100)):
      self.n += 1
      out = self.c.update(self.mode, self.lens, lat, v, hand, signal, model or frame(), alive and self.n % 5 == 0, alive)
    return out


def closed_loop(mode, v, seconds=240., own_place=.137, curvature=0.):
  """The driving model as fitted on the drives of 2026-12-25..31: it pulls the car back to its own place in the lane."""
  car, ka, kb = Car(mode), .25 / v ** 2, .9 / v
  a, b, extra = own_place, 0., 0.
  for i in range(round(seconds * 20)):
    if i:
      b -= v * (ka * (a - own_place) + kb * b + extra) * .05
      a += v * b * .05
    extra = car.run(.05, frame(a, curvature), v)
  return a, car.c


@pytest.mark.parametrize("offset,direction", [(.14, 1), (-.14, -1)])
def test_pushes_toward_the_middle(offset, direction):
  # curvature right positive, as on this car: left of the middle needs a push to the right
  assert Car().run(30., frame(offset)) * direction > 0.


@pytest.mark.parametrize("mode", [lc.HALF, lc.ON])
def test_never_more_than_the_limit(mode):
  car = Car(mode)
  assert car.run(300., frame(1.)) * FAST ** 2 == pytest.approx(lc.LIMIT[mode])
  car = Car(mode)
  assert car.run(300., frame(-1.)) * FAST ** 2 == pytest.approx(-lc.LEFT_LIMIT)


@pytest.mark.parametrize("v", [50. * KPH, 80. * KPH, 110. * KPH])
def test_half_moves_the_car_five_to_seven_cm(v):
  a, _ = closed_loop(lc.HALF, v)
  assert .05 <= .137 - a <= .07


@pytest.mark.parametrize("v", [50. * KPH, 80. * KPH, 110. * KPH])
def test_on_brings_it_to_the_middle(v):
  a, c = closed_loop(lc.ON, v)
  assert abs(a) < .01 and c.accel < lc.LIMIT[lc.ON]


def test_nothing_in_right_bends_but_in_left_ones():
  assert closed_loop(lc.HALF, FAST, curvature=.001)[0] == pytest.approx(.137)
  car = Car()
  car.run(60.)
  assert car.run(10., frame(curvature=.001)) == 0.
  assert car.run(10., frame(curvature=-.001)) * FAST ** 2 == pytest.approx(lc.LIMIT[lc.HALF])


def test_bends_teach_it_nothing():
  car = Car()
  car.run(5., frame(offset=0., curvature=-.001))
  assert car.c.learned == pytest.approx(0., abs=1e-4)
  before = car.c.learned
  car.run(60., frame(curvature=-.001))
  assert car.c.learned == before and car.c.state == lc.STATE_HOLDING


@pytest.mark.parametrize("reason", [{"signal": True}, {"hand": True}, {"alive": False}])
def test_lets_go(reason):
  car = Car(lc.ON)
  car.run(300., frame(.3))
  assert car.c.accel == pytest.approx(.06)
  learned = car.c.learned
  assert car.run(2.1, frame(.3), **reason) == 0.
  assert car.c.learned == learned and car.c.state == lc.STATE_PAUSED


def test_waits_before_it_measures_again():
  for reason, wait in (({"signal": True}, lc.SIGNAL_WAIT_S), ({"hand": True}, lc.HAND_WAIT_S)):
    car = Car(lc.ON)
    car.run(30.)
    car.run(.5, **reason)
    learned = car.c.learned
    car.run(wait - .1)
    assert car.c.learned == learned
    car.run(1.)
    assert car.c.learned > learned


@pytest.mark.parametrize("bad", [{"prob": .5}, {"prob_right": .5}, {"width": 2.5}, {"width": 4.5}, {"offset": float("nan")}])
def test_bad_lines(bad):
  car = Car()
  car.run(60.)
  held = car.c.accel
  car.run(9.5, frame(**bad))
  assert car.c.accel == held and car.c.state == lc.STATE_HOLDING      # for a while the last value is good
  assert car.run(3., frame(**bad)) == 0. and car.c.state == lc.STATE_PAUSED
  assert Car().run(60., frame(**bad)) == 0.


def test_no_lines_in_the_message():
  empty = SimpleNamespace(laneLines=[], laneLineProbs=[], action=SimpleNamespace(desiredCurvature=0.))
  assert Car().run(20., empty) == 0.


def test_speed():
  assert Car().run(60., v=44. * KPH) == 0.                           # not measured
  car = Car()
  car.run(60.)
  v = 40. * KPH
  assert car.run(5., v=v) * v ** 2 == pytest.approx(lc.LIMIT[lc.HALF] / 2.)
  assert car.run(5., v=35. * KPH) == pytest.approx(0., abs=1e-9)
  assert car.run(5., v=0.) == 0.


def test_steering_off_and_the_setting_off():
  car = Car()
  car.run(60.)
  assert car.run(.01, lat=False) == 0. and car.c.state == lc.STATE_OFF
  assert car.c.learned > 0.                                          # still known when the steering comes back
  assert 0. < car.run(.01) * FAST ** 2 <= lc.RISE * .01 + 1e-9       # and then gently
  car.mode = lc.OFF
  assert car.run(1.) == 0. and car.c.learned == 0.


def test_back_to_half_takes_the_half_limit():
  car = Car(lc.ON)
  car.run(300., frame(.3))
  car.mode = lc.HALF
  assert car.run(5., frame(.3)) * FAST ** 2 == pytest.approx(lc.LIMIT[lc.HALF])


def test_never_jumps():
  car, last = Car(lc.ON), 0.
  for i in range(60):
    for _ in range(50):
      car.run(.01, frame(.3, curvature=.001 if i % 7 == 3 else 0.), signal=i % 11 == 5)
      assert abs(car.c.accel - last) <= lc.FALL * .01 + 1e-9
      last = car.c.accel


def test_the_lens_counts():
  # the lens 5 cm right of the car's middle sees the lane's middle 5 cm less to the right than the car is off
  assert lc.EquinoxLaneCentre.lane_offset(frame(.09), .05) == pytest.approx(.14)
  assert Car(lens=-.14).run(60., frame(.14)) == pytest.approx(0., abs=1e-9)


@pytest.mark.parametrize("wrong", [.4, -.4])
def test_a_wrong_line_for_20_s_moves_the_car_little(wrong):
  v, own = FAST, .137
  for mode, most in ((lc.HALF, .09), (lc.ON, .16)):
    car, ka, kb = Car(mode), .25 / v ** 2, .9 / v
    a, b, extra, before, moved = own, 0., 0., None, 0.
    for i in range(20 * 260):
      b -= v * (ka * (a - own) + kb * b + extra) * .05
      a += v * b * .05
      if i == 20 * 200:
        before = a
      if before is not None:
        moved = max(moved, abs(a - before))
      extra = car.run(.05, frame(a + (wrong if 200 <= i / 20 < 220 else 0.)), v)
    assert moved < most and -.11 < a < .165


def test_controlsd_adds_it():
  from cereal import car, custom, log
  from opendbc.car.gm.interface import CarInterface

  from openpilot.common.params import Params
  from openpilot.selfdrive.controls.controlsd import Controls

  for car_model in ("CHEVROLET_EQUINOX_CC", "CHEVROLET_EQUINOX"):
    CP = CarInterface.get_non_essential_params(car_model)
    CarInterface.configure_torque_tune(CP.carFingerprint, CP.lateralTuning)
    params = Params()
    params.put("CarParams", CP.to_bytes())
    params.put("FrogPilotCarParams", custom.FrogPilotCarParams.new_message().to_bytes())
    controlsd = Controls()
    controlsd.frogpilot_toggles.equinox_lane_centre, controlsd.frogpilot_toggles.equinox_lens_offset = lc.HALF, 0.
    model = log.ModelDataV2.new_message()
    model.laneLines = [{"y": line.y} for line in frame().laneLines]
    model.laneLineProbs = frame().laneLineProbs
    data = controlsd.sm.data
    data["modelV2"] = model
    data["frogpilotCarState"] = custom.FrogPilotCarState.new_message(alwaysOnLateralAllowed=True)
    data["frogpilotPlan"] = custom.FrogPilotPlan.new_message(lateralCheck=True)
    data["selfdriveState"] = log.SelfdriveState.new_message(active=True, enabled=True)
    controlsd.sm.alive["modelV2"] = True

    def drive(seconds, controlsd=controlsd, data=data, **state):
      data["carState"] = car.CarState.new_message(vEgo=FAST, **state)
      for i in range(round(seconds * 100)):
        controlsd.sm.updated["modelV2"] = i % 5 == 0
        CC, _ = controlsd.state_control()
      return CC.actuators.curvature * FAST ** 2

    if car_model == "CHEVROLET_EQUINOX":
      assert controlsd.equinox_lane_centre is None and drive(30.) == 0.
      continue
    assert drive(60.) == pytest.approx(lc.LIMIT[lc.HALF], rel=1e-3)
    CC, lac_log = controlsd.state_control()
    controlsd.sm.updated["modelV2"] = True
    controlsd.publish(CC, lac_log)
    assert drive(2., rightBlinker=True) == pytest.approx(0., abs=1e-6)
    drive(10.)
    data["frogpilotModelV2"] = custom.FrogPilotModelDataV2.new_message(equinoxDesire=1)
    assert drive(2.) == pytest.approx(0., abs=1e-6)
