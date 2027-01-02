"""Equinox custom: what the parts of the comma-pedal Equinox add to the plan (equinox_longitudinal_planner.py)."""
from types import SimpleNamespace as N
from unittest import mock

from opendbc.car.gm.values import CAR as GM, GMFlags
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_brake_places as bp
from openpilot.frogpilot.selfdrive.controls.lib import equinox_follow_gap as fg
from openpilot.frogpilot.selfdrive.controls.lib import equinox_longitudinal_planner as elp
from openpilot.frogpilot.selfdrive.controls.lib import equinox_soft_return as sr
from openpilot.frogpilot.selfdrive.controls.lib.equinox_pedal_level import mid_ceiling
from openpilot.selfdrive.modeld.constants import ModelConstants

Personality = log.LongitudinalPersonality
Source = log.LongitudinalPlan.LongitudinalPlanSource
T = ModelConstants.T_IDXS
ON = {"equinox_launch_boost": True, "equinox_standstill_launch": True, "equinox_engine_brake": 2, "equinox_pedal_level": 1, "equinox_soft_return": True}


class SubMaster(dict):
  def __init__(self, services):
    super().__init__(services)
    self.alive = dict.fromkeys([*services], True)
    self.valid = dict.fromkeys([*services], True)
    self.recv_time = dict.fromkeys([*services], 0.)

  def all_checks(self, service_list=None):
    return all(self.alive[s] and self.valid[s] for s in service_list or self)


def lead(d=0., v=0., v_ego=0.):
  return N(present=d > 0., dRel=d, vLead=v, vRel=v - v_ego, aLeadK=0., modelProb=1. if d > 0. else 0.)


def scene(v_ego=0., a_ego=0., lead_one=None, accel=0.5, brake=False, should_stop=False, brake_probs=0.02, speeds=None,
          personality=Personality.standard):
  speeds = speeds or [max(v_ego + accel * t, 0.) for t in T]
  lead_one = lead_one or lead()
  v = lead_one.vLead
  return SubMaster({
    "carState": N(vEgo=v_ego, vEgoCluster=v_ego, aEgo=a_ego, gasPressed=False, brakePressed=brake, standstill=v_ego < 0.01, canValid=True, parkingBrake=False,
                  leftBlinker=False, rightBlinker=False,
                  gearShifter=car.CarState.GearShifter.drive),
    "carControl": N(enabled=True, longActive=not brake, orientationNED=[0., 0., 0.],
                    actuators=N(accel=accel)),
    "carOutput": N(actuatorsOutput=N(gas=0.1)),
    "controlsState": N(curvature=0.),
    "equinoxCarState": N(equinoxMainPaused=False, equinoxEbHolding=False),
    "equinoxNavi": custom.EquinoxNavi.new_message(),
    "equinoxModel": custom.EquinoxModel.new_message(),
    "gpsLocation": N(latitude=37., longitude=127., horizontalAccuracy=2., hasFix=True, speed=v_ego, bearingDeg=0.),
    "selfdriveState": N(personality=personality),
    "radarState": N(leadOne=lead_one, leadTwo=lead(), radarErrors=N(canError=False, radarUnavailableTemporary=False)),
    "modelV2": N(velocity=N(t=T, x=speeds), position=N(x=[100.]), action=N(desiredAcceleration=accel, shouldStop=should_stop),
                 leadsV3=[N(prob=lead_one.modelProb, v=[v, v + 1., v + 2.], a=[0.8, 0.5, 0.2])] * 2,
                 meta=N(laneChangeState=log.LaneChangeState.off,
                        disengagePredictions=N(brakeDisengageProbs=[brake_probs] * 5, gasDisengageProbs=[0.004] * 5,
                                               brake3MetersPerSecondSquaredProbs=[0.] * 5))),
  })


class Drive:
  def __init__(self):
    self.planner = elp.EquinoxLongitudinalPlanner(log_files=False)
    self.now = 100.

  def step(self, sm, seconds=DT_MDL, toggles=ON, source=Source.lead0, a_target=0.5):
    for _ in range(round(seconds / DT_MDL)):
      self.now += DT_MDL
      self.plan = N(max_acceleration=2., t_follow=1.45, jerk_factor=1., v_cruise=20.)
      with mock.patch.object(elp.time, "monotonic", lambda: self.now):
        self.planner.update(sm, N(**toggles) if toggles is not None else None, self.plan, a_target=a_target, source=source, fcw=False, v_cruise=20.)
    return self

  def message(self, sm):
    pm = mock.Mock()
    self.planner.publish(sm, pm)
    name, msg = pm.send.call_args.args
    assert name == "equinoxPlan" and msg.valid
    return msg.equinoxPlan


def pull_away(drive, seconds=1., **kwargs):
  """A car that stood 5 m ahead for 3 s goes."""
  drive.step(scene(lead_one=lead(5., 0.), accel=0., should_stop=True), 3., **kwargs)
  for i in range(round(seconds / DT_MDL)):
    v = min(1. + i * DT_MDL, 3.)
    sm = scene(lead_one=lead(5.3 + i * 0.08, v), **kwargs.pop("scene", {}))
    drive.step(sm, **kwargs)
  return sm


def test_only_the_pedal_equinox():
  for fingerprint, flags, want in ((GM.CHEVROLET_EQUINOX_CC, GMFlags.PEDAL_LONG, True), (GM.CHEVROLET_EQUINOX_CC, 0, False),
                                   (GM.CHEVROLET_BOLT_CC, GMFlags.PEDAL_LONG, False)):
    assert elp.EquinoxLongitudinalPlanner.is_for(car.CarParams.new_message(carFingerprint=fingerprint, flags=int(flags))) == want


def test_model_plan_refuses_a_launch_only_when_it_wants_no_speed():
  def source(model_accel, should_stop=False):
    return elp.EquinoxLongitudinalPlanner.launch_source([(0.9, Source.lead0, False), (1.2, Source.cruise, False), (model_accel, Source.e2e, should_stop)])

  assert source(0.4) == source(1.5) == Source.lead0
  assert source(0.) == source(-0.5) == source(0.05, True) == Source.e2e


def test_starts_from_a_stop_behind_a_car_that_goes():
  drive = Drive()
  plan = drive.message(pull_away(drive))
  assert plan.equinoxStandstillGo and plan.equinoxLaunchActive and plan.equinoxLaunchFloor > 0.


@pytest.mark.parametrize("toggles", [None, {}, {**ON, "equinox_standstill_launch": False}, {**ON, "equinox_launch_boost": False}])
def test_no_start_with_the_setting_off(toggles):
  drive = Drive()
  plan = drive.message(pull_away(drive, toggles=toggles))
  assert not plan.equinoxStandstillGo and not plan.equinoxLaunchActive


@pytest.mark.parametrize("change", ["should_stop", "red_light", "main", "brake", "e2e", "radar"])
def test_what_refuses_the_start(change):
  drive = Drive()
  drive.step(scene(lead_one=lead(5., 0.), accel=0., should_stop=True), 3.)
  for i in range(20):
    sm = scene(lead_one=lead(5.3 + i * 0.08, min(1. + i * DT_MDL, 3.)), should_stop=change == "should_stop", brake=change == "brake")
    sm["equinoxCarState"].equinoxMainPaused = change == "main"
    sm.valid["radarState"] = change != "radar"
    if change == "red_light":
      drive.planner.stop_light.update = lambda *_: True
    drive.step(sm, source=Source.e2e if change == "e2e" else Source.lead0)
    assert not drive.planner.launch.standstill_go


def test_rolling_launch_shortens_the_gap():
  drive = Drive()
  drive.planner.follow.update = lambda *_: 1.45
  pull_away(drive, 0.5)
  for i in range(20):
    drive.step(scene(v_ego=1.5, a_ego=0.5, lead_one=lead(7. + i * 0.05, 3., 1.5)))
  assert drive.plan.t_follow < 1.45 and drive.planner.launch.active
  drive.step(scene(v_ego=1.5, lead_one=lead(8., 3., 1.5), brake=True))
  assert not drive.planner.launch.active                 # the brake ends it at once


def test_pedal_level_lowers_the_ceiling():
  for v_ego in (0., 10., 25.):
    assert Drive().step(scene(v_ego=v_ego), toggles=None).plan.max_acceleration == pytest.approx(mid_ceiling(v_ego))
  low, high = (Drive().step(scene(v_ego=10.), toggles={**ON, "equinox_pedal_level": level}).plan.max_acceleration for level in (0, 2))
  assert low < mid_ceiling(10.) < high <= 2.


def test_engine_braking_goes_out_only_when_it_is_on():
  sm = scene(v_ego=14., lead_one=lead(22., 9., 14.), accel=-0.8)
  for level, want in ((0, False), (2, True)):
    plan = Drive().step(sm, 2., toggles={**ON, "equinox_engine_brake": level}, a_target=-0.3)
    plan = plan.message(sm)
    assert plan.equinoxEbStrength > 0.1 and plan.equinoxEbActive == want      # worked out at Off too, for the log
  assert plan.equinoxEbDepth == pytest.approx(0.35)


def test_broken_engine_braking_lets_go():
  drive = Drive()
  sm = scene(v_ego=14., lead_one=lead(22., 9., 14.), accel=-0.8)
  assert drive.step(sm, 2.).message(sm).equinoxEbActive
  drive.planner.engine_brake.update = mock.Mock(side_effect=ValueError)
  plan = drive.step(sm).message(sm)
  assert not plan.equinoxEbActive and plan.equinoxPedalRiseScale > 0.


def settled(personality, v_ego=20., toggles=ON):
  """The following time behind a car at the same speed, at the gap it asks for."""
  drive, gap = Drive(), 40.
  for _ in range(400):
    drive.step(scene(v_ego=v_ego, lead_one=lead(gap, v_ego, v_ego), personality=personality), toggles=toggles)
    gap += 0.05 * (elp.STOP_DISTANCE + drive.plan.t_follow * v_ego - gap)
  return drive.plan.t_follow


def test_the_gap_is_the_band_of_the_profile():
  close, standard, relaxed = (settled(p, 10.) for p in (Personality.aggressive, Personality.standard, Personality.relaxed))
  assert close < standard < relaxed
  for t, profile in ((close, fg.TRAFFIC), (standard, fg.STANDARD), (relaxed, "relaxed")):
    low, _, high = fg.band(10., 1., profile)
    assert low <= t <= high
  assert settled(Personality.standard, toggles=None) == settled(Personality.standard)      # no setting of its own


def test_quicker_plan_behind_a_car_that_pulls_away():
  drive = Drive().step(scene(v_ego=14., lead_one=lead(45., 17., 14.)), 1.)
  assert drive.plan.jerk_factor == 0.5
  assert drive.step(scene(v_ego=14., lead_one=lead(25., 14., 14.)), 1.).plan.jerk_factor == 1.


def test_motorway_is_high_for_auto():
  def ceiling(highway=True, active=1, age=0., level=3):
    drive = Drive()
    for _ in range(600):
      sm = scene(v_ego=25.)
      sm["equinoxNavi"] = N(active=active, isHighway=highway)
      sm.recv_time["equinoxNavi"] = drive.now - age
      drive.step(sm, toggles={**ON, "equinox_pedal_level": level})
    return drive.plan.max_acceleration
  mid, high = (ceiling(False, level=level) for level in (1, 2))
  assert ceiling() == pytest.approx(high) and high > mid
  for other in ({"highway": False}, {"active": 0}, {"age": 1.}):
    assert ceiling(**other) == pytest.approx(mid), other
  assert ceiling(level=1) == pytest.approx(mid)          # the driver's own choice stays


def released(toggles=ON, lead_one=None, drive=None):
  drive = drive or Drive()
  drive.step(scene(v_ego=15., lead_one=lead_one, brake=True), 1., toggles=toggles, a_target=0.)
  return drive.step(scene(v_ego=15., lead_one=lead_one), 0.5, toggles=toggles, a_target=0.)


def test_no_pull_right_after_a_brake():
  drive = released()
  assert drive.plan.max_acceleration < 0.05 and drive.message(scene()).equinoxSoftReturn == sr.HOLDING
  drive.step(scene(v_ego=15.), 10.)
  assert drive.plan.max_acceleration == pytest.approx(mid_ceiling(15.)) and drive.message(scene()).equinoxSoftReturn == sr.IDLE
  for other in (released({**ON, "equinox_soft_return": False}), released(lead_one=lead(20., 15., 15.)), released(None)):
    assert other.plan.max_acceleration == pytest.approx(mid_ceiling(15.)) and other.message(scene()).equinoxSoftReturn == sr.IDLE


def test_less_acceleration_on_a_free_road_before_a_brake():
  drive = Drive()
  drive.planner.free_accel.model = N(predict=lambda x: 0.45)
  drive.step(scene(v_ego=15.), 3.)
  assert 0. < drive.plan.max_acceleration < 0.25 and drive.message(scene()).equinoxSoftReturn == elp.FREE_ACCEL
  assert drive.planner.pedal_eased(drive.now)


def with_navi(v_kph, **navi):
  sm = scene(v_ego=v_kph / 3.6, accel=0.)
  for key, value in {"active": 1, **navi}.items():
    setattr(sm["equinoxNavi"], key, value)
  return sm


CAMERA = {"camType": 1, "camLimitSpeed": 50, "camLimitSpeedLeftDist": 60}
TURN = {"atcType": "turn left", "xTurnInfo": 1, "xDistToTurn": 60., "atcDesiredSpeed": 25., "atcTargetSpeed": 20., "atcTargetDist": 55.}


@pytest.mark.parametrize("navi, toggles, source, cap_kph", [
  (CAMERA, {"equinox_camera": True}, 1, 47.5), (CAMERA, {}, 0, 0.),
  ({"sectionLimitSpeed": 50, "sectionLeftDist": 900}, {"equinox_camera": True}, 2, 47.5),
  ({"camType": 22, "camLimitSpeedLeftDist": 15, "bumpLeftDist": 15}, {"equinox_camera": True}, 3, 30.),
  (TURN, {"equinox_atc": 2}, 4, 25.), (TURN, {"equinox_atc": 1}, 0, 0.), (TURN, {}, 0, 0.),
  ({**TURN, **CAMERA}, {"equinox_atc": 2, "equinox_camera": True}, 4, 25.)])
def test_slower_for_cameras_and_turns(navi, toggles, source, cap_kph):
  drive, sm = Drive(), with_navi(60., **navi)
  for _ in range(20):
    sm.recv_time["equinoxNavi"] = drive.now
    drive.step(sm, toggles={**ON, **toggles})
  plan = drive.message(sm)
  assert plan.equinoxSpeedSource == source and plan.equinoxSpeedCapKph == pytest.approx(cap_kph, abs=.6)
  assert drive.plan.v_cruise == pytest.approx(cap_kph / 3.6 if source else 20., abs=.2)
  drive.step(sm, 1., toggles={**ON, **toggles})                            # the phone is silent
  assert drive.plan.v_cruise == 20. and drive.message(sm).equinoxSpeedSource == 0


def test_the_voices_at_a_standstill():
  on = {**ON, "green_light_alert": True, "lead_departing_alert": True}

  def frames(toggles, signal=False, car_ahead=None):
    drive, sm, heard = Drive(), scene(lead_one=car_ahead), []
    sm["carState"].leftBlinker = signal
    for speed in (0., 8.):
      sm["modelV2"].velocity.x = [speed] * len(T)
      for _ in range(60):
        drive.step(sm, toggles=toggles)
        heard.append(drive.message(sm).equinoxGreenLight)
    return sum(heard[:60]), sum(heard[60:])
  assert frames(on)[0] == 0 and frames(on)[1] > 40
  assert frames(ON) == (0, 0) and frames(on, signal=True) == (0, 0) and frames(on, car_ahead=lead(5., 0.)) == (0, 0)

  def departed(toggles):
    drive, heard = Drive(), 0
    drive.step(scene(lead_one=lead(5., 0.), accel=0., should_stop=True), 3., toggles=toggles)
    for i in range(80):
      sm = scene(lead_one=lead(5. + i * .15, 3.), accel=0., should_stop=True)
      heard += drive.step(sm, toggles=toggles).message(sm).equinoxLeadDeparted
    return heard
  assert departed(on) == 1 and departed(ON) == 0


def test_broken_navigation_leaves_the_drivers_speed():
  drive, sm = Drive(), with_navi(60., **CAMERA)
  drive.planner.speed.update = mock.Mock(side_effect=ValueError)
  sm.recv_time["equinoxNavi"] = drive.now
  drive.step(sm, toggles={**ON, "equinox_camera": True})
  assert drive.plan.v_cruise == 20. and drive.planner.atc is None and drive.message(sm).equinoxSpeedSource == 0


def test_a_broken_part_ends_alone():
  drive = Drive()
  drive.planner.soft_return.update = drive.planner.free_accel.update = mock.Mock(side_effect=ValueError)
  released(drive=drive)
  assert drive.planner.soft_return is None and drive.planner.free_accel is None
  assert drive.plan.max_acceleration == pytest.approx(mid_ceiling(15.)) and drive.message(scene()).equinoxPedalRiseScale > 0.
  drive.planner.brake_places = N(update=mock.Mock(side_effect=ValueError))
  drive.step(scene(v_ego=15.))
  assert drive.planner.brake_places is None and drive.planner.engine_brake is not None


def test_a_remembered_place_starts_engine_braking(tmp_path):
  def drive_past(mode, brake_at=None, drives=(1, 2)):
    """The same road again, 15 m/s north. Returns where engine braking was on."""
    on = []
    for day in drives:
      drive = Drive()
      drive.now += day * 1000.
      drive.planner.brake_places = bp.BrakePlaces(str(tmp_path / "p.bin"), lambda *_: None, lambda job, *args: job(*args)).start()
      for i in range(round(400. / 15. / DT_MDL)):
        x = i * 15. * DT_MDL
        sm = scene(v_ego=15., accel=0., lead_one=lead(40., 15., 15.), brake=brake_at is not None and brake_at <= x < brake_at + 10., brake_probs=0.)
        sm["gpsLocation"].latitude = 37. + x / bp.M_PER_DEG
        sm.recv_time["gpsLocation"] = drive.now + DT_MDL - 0.01
        drive.planner.gps_service = "gpsLocation"
        drive.planner.engine_brake.model = N(predict=lambda _: 0.14)      # some chance, not enough by itself
        with mock.patch.object(elp.time, "time", lambda day=day: 1.8e9 + day * 1e5):
          drive.step(sm, toggles={**ON, "equinox_brake_places": mode}, a_target=0.)
        if drive.planner.engine_brake.active:
          on.append(x)
      drive.planner.brake_places.update(drive.now + 0.05, 1.8e9 + day * 1e5, mode, 0., False, False, None)      # stopped: written down
    return on, drive.message(sm)

  assert drive_past(bp.ON, 300.)[0] == []
  on, _ = drive_past(bp.ON, drives=(3,))
  assert on and 300. - bp.AHEAD_S * 15. - 10. <= on[0] <= 250.
  assert drive_past(bp.LOG, drives=(4,))[0] == []        # learned and logged only
  assert drive_past(bp.OFF, drives=(5,))[0] == []


def test_red_light():
  light = elp.StopLight()
  stopping = [max(10. - 2. * t, 0.) for t in T]
  for _ in range(40):
    light.update(10., False, scene(v_ego=10., speeds=stopping)["modelV2"], lead())
  assert light.detected
  assert not any(elp.StopLight().update(10., False, scene(v_ego=10.)["modelV2"], lead()) for _ in range(40))
  light = elp.StopLight()
  for _ in range(40):                                    # slowing for the car ahead is no red light
    light.update(10., False, scene(v_ego=10., speeds=stopping)["modelV2"], lead(15., 5., 10.))
  assert not light.detected


TestEquinoxLongitudinalPlanner = pytest.collect(globals())
