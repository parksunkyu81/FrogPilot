from types import SimpleNamespace

from opendbc.car.gm import carcontroller as cc
from opendbc.car.gm.values import CAR, CarControllerParams
from opendbc.car.structs import CarParams
from openpilot.frogpilot.common.tests import equinox_cases as pytest

FRAME_NS = 10_000_000


class Panda:
  """What the panda does with a steering message (safety/lateral.h, no driver torque): a refused one puts its rate limit back to 0."""
  def __init__(self, gm_frame, torque_frame):
    self.gm_frame, self.torque_frame, self.last = gm_frame, torque_frame, 0

  def passes(self, frame, torque, active):
    allowed = frame >= self.torque_frame
    ok = frame >= self.gm_frame and (active or torque == 0)
    if allowed:
      up, down = CarControllerParams.STEER_DELTA_UP, CarControllerParams.STEER_DELTA_DOWN
      high = min(max(self.last, 0) + up, max(self.last - down, CarControllerParams.STEER_MAX))
      low = max(min(self.last, 0) - up, min(self.last + down, -CarControllerParams.STEER_MAX))
      ok &= low <= torque <= high
    else:
      ok &= torque == 0
    self.last = torque if ok and allowed else 0
    return ok


def drive(gm_frame, torque_frame=None, frames=300, torque=1., lat_from=0, fingerprint=CAR.CHEVROLET_EQUINOX_CC, lost=()):
  """The steering messages of CarController.update: [(frame, torque, active, passed)]. A message is back two frames after it was sent."""
  panda = Panda(gm_frame, gm_frame if torque_frame is None else torque_frame)
  c = cc.CarController.__new__(cc.CarController)
  c.CP = CarParams(carFingerprint=fingerprint, networkLocation=CarParams.NetworkLocation.fwdCamera, openpilotLongitudinalControl=False)
  c.params = CarControllerParams(c.CP)
  c.apply_torque_last = c.last_steer_frame = c.equinox_release_until = c.lka_steering_cmd_counter = 0
  c.equinox_steer_started, c.equinox_steer_loopback_ts = False, 0
  cs = SimpleNamespace(loopback_lka_steering_cmd_ts_nanos=0, loopback_lka_steering_cmd_updated=False, pt_lka_steering_cmd_counter=0,
                       cam_lka_steering_cmd_counter=0, out=SimpleNamespace(steeringTorque=0.))
  out, back = [], []

  class Sent(Exception):
    pass

  for frame in range(1, frames):
    c.frame = frame
    cs.loopback_lka_steering_cmd_updated = bool(back) and back[0] <= frame
    if cs.loopback_lka_steering_cmd_updated:
      cs.loopback_lka_steering_cmd_ts_nanos = back.pop(0) * FRAME_NS
    cs.cam_lka_steering_cmd_counter = c.lka_steering_cmd_counter - 1
    sent = []
    c.packer_pt = SimpleNamespace(make_can_msg=lambda name, bus, values, sent=sent: sent.append(values))

    class CarControl:
      latActive = frame >= lat_from
      actuators = SimpleNamespace(torque=torque)
      hudControl = SimpleNamespace(visualAlert=None, setSpeed=0.)

    # only the steering part of update(): it ends where the pedal begins
    class Params:
      def __getattr__(self, name):
        if name == "openpilotLongitudinalControl":
          raise Sent
        return getattr(c_params, name)
    c_params, c.CP = c.CP, Params()
    try:
      c.update(CarControl, cs, frame * FRAME_NS, None)
    except Sent:
      pass
    c.CP = c_params
    for m in sent:
      ok = frame not in lost and panda.passes(frame, m["LKASteeringCmd"], m["LKASteeringCmdActive"])
      out.append((frame, m["LKASteeringCmd"], bool(m["LKASteeringCmdActive"]), ok))
      if ok:
        back.append(frame + 2)
  return out


def silence(messages, since):
  """The longest time without a message for the EPS from there on, in frames."""
  times = [since] + [f for f, _, _, ok in messages if ok and f >= since]
  return max(b - a for a, b in zip(times, times[1:], strict=False))


@pytest.mark.parametrize("gm_frame", list(range(10, 80)))
def test_the_eps_hears_us_as_soon_as_the_panda_is_ready(gm_frame):
  m = drive(gm_frame)
  assert silence(m, gm_frame) <= 4
  assert all(ok for f, _, _, ok in m if f >= gm_frame)
  assert all(torque == 0 and not active for f, torque, active, _ in m if f < gm_frame)
  assert max(t for _, t, _, _ in m) == CarControllerParams.STEER_MAX


@pytest.mark.parametrize("wait", [1, 2, 3, 5, 10, 50, 100])
def test_a_panda_that_refuses_torque_a_little_longer(wait):
  m = drive(30, 30 + wait)
  assert silence(m, 30) <= 7
  first = next(f for f, t, _, ok in m if ok and t)
  assert first <= 30 + wait + 6
  assert all(ok for f, _, _, ok in m if f >= first)


def test_the_ramp_is_the_usual_one():
  torque = [t for _, t, _, ok in drive(30) if ok and t]
  assert torque[:5] == [10, 20, 30, 40, 50]
  assert max(b - a for a, b in zip(torque, torque[1:], strict=False)) == CarControllerParams.STEER_DELTA_UP
  assert min(drive(30, torque=-1.), key=lambda x: x[1])[1] == -CarControllerParams.STEER_MAX


def test_nothing_changes_once_it_has_started():
  m = drive(10, frames=400)
  at = next(f for f, t, _, _ in m if t == CarControllerParams.STEER_MAX) + 9
  lost = drive(10, frames=400, lost=(at,))         # one answer missing in the middle of a drive
  assert [x[:3] for x in lost if x[0] <= at] == [x[:3] for x in m if x[0] <= at]
  assert next(t for f, t, _, _ in lost if f > at) == CarControllerParams.STEER_MAX


def test_steering_that_starts_later():
  m = drive(10, lat_from=150)
  assert all(ok for f, _, _, ok in m if f >= 10)
  assert next(f for f, t, _, _ in m if t) <= 160


def test_other_cars_are_as_before():
  m = drive(50, fingerprint=CAR.CHEVROLET_SILVERADO)
  assert m[0][1] == CarControllerParams.STEER_DELTA_UP and m[0][2]


TestEquinoxSteerStart = pytest.collect(globals())
