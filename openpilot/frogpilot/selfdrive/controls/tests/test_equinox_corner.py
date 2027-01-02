from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib.equinox_corner import MIN_STEER_SPEED, EquinoxCornerWarning, EquinoxSteerLimit

DT = 0.05


def drive(w, seconds, v_kph=25., accel=0., angle=0., lat=True, pressed=False):
  v = v_kph / 3.6
  shown = [w.active] + [w.update(DT, lat, pressed, v, accel, angle) for _ in range(round(seconds / DT))]
  return sum(b and not a for a, b in zip(shown, shown[1:], strict=False))  # notices started


def test_no_warning_for_tight_corners():
  # removed 2026-12-22: a corner past the 300 torque cap no longer warns
  assert drive(EquinoxCornerWarning(), 4., angle=30.) == 0


def test_cutoff():
  kph = MIN_STEER_SPEED * 3.6 + 2.
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120.) == 1
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=5.) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=0.5, angle=120.) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120., lat=False) == 0
  assert drive(EquinoxCornerWarning(), 1., v_kph=kph, accel=-0.8, angle=120., pressed=True) == 0


def test_early_notice_under_15():
  assert drive(EquinoxCornerWarning(), 1., v_kph=14., accel=-0.5, angle=120.) == 1
  assert drive(EquinoxCornerWarning(), 1., v_kph=14., accel=-0.1, angle=120.) == 0   # steady speed
  assert drive(EquinoxCornerWarning(), 1., v_kph=18., accel=-0.9, angle=120.) == 0   # still too fast for it
  assert drive(EquinoxCornerWarning(), 1., v_kph=18., accel=-3., angle=-120.) == 1   # hard braking
  assert drive(EquinoxCornerWarning(), 1., v_kph=9.5, accel=-0.5, angle=120.) == 0   # already off


def test_ends_with_the_hand_on_or_speeding_up():
  for kw in ({"accel": 0.5}, {"pressed": True}, {"lat": False}):
    w = EquinoxCornerWarning()
    a = {"v_kph": 13., "accel": -0.5, "angle": 120.}
    assert drive(w, 0.5, **a) == 1 and w.active
    drive(w, 0.35, **(a | kw))
    assert not w.active, kw


def test_warns_once_per_slowdown():
  kph = MIN_STEER_SPEED * 3.6 + 2.
  w = EquinoxCornerWarning()
  assert drive(w, 1., v_kph=kph, accel=-0.8, angle=120.) == 1
  assert drive(w, 0.5, v_kph=kph, accel=-0.8, angle=120.) == 0
  assert drive(w, 2.5) == 0
  assert drive(w, 1., v_kph=kph, accel=-0.8, angle=120.) == 1


def limit(w, seconds, v_kph=30., torque=-1., planned=0.035, held=0.0238, lat=True, pressed=False):
  """Voices started. The numbers are the right-hand ramp of 2026-12-31 10:17:41."""
  shown = [w.active] + [w.update(DT, lat, pressed, v_kph / 3.6, torque, planned, held) for _ in range(round(seconds / DT))]
  return sum(b and not a for a, b in zip(shown, shown[1:], strict=False))


def test_the_steering_limit_speaks_at_30_kph():
  w = EquinoxSteerLimit()
  assert limit(w, 0.4) == 0 and limit(w, 0.2) == 1                                  # after half a second
  assert limit(w, 8.) == 0 and w.active                                             # once, the text stays
  assert limit(EquinoxSteerLimit(), 2., torque=1., planned=-0.035, held=-0.0238) == 1


def test_no_voice_while_the_car_follows_or_has_torque_left():
  assert limit(EquinoxSteerLimit(), 5., held=0.0306, planned=0.031) == 0
  assert limit(EquinoxSteerLimit(), 5., torque=-0.9) == 0
  assert limit(EquinoxSteerLimit(), 5., torque=1.) == 0                             # full torque the other way: leaving the corner
  assert limit(EquinoxSteerLimit(), 5., v_kph=12.) == 0                             # little lateral accel
  assert limit(EquinoxSteerLimit(), 5., lat=False) == 0


def test_no_voice_with_the_hand_on_the_wheel():
  w = EquinoxSteerLimit()
  assert limit(w, 3., pressed=True) == 0
  assert limit(w, 1.5) == 0 and limit(w, 1.) == 1                                   # let go of it, and still short
  limit(w, DT, pressed=True)
  assert not w.active


def test_one_voice_per_corner():
  w = EquinoxSteerLimit()
  assert limit(w, 2.) == 1
  assert limit(w, 1., torque=-0.5) == 0 and not w.active
  assert limit(w, 2.) == 0                                                          # the same corner
  assert limit(w, 2.5, torque=-0.5) == 0
  assert limit(w, 2.) == 1                                                          # the next one


TestEquinoxCorner = pytest.collect(globals())
