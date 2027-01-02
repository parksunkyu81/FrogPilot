"""The remembered speed cameras (equinox_camera_memory.py)."""
import json
import math
from types import SimpleNamespace

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.selfdrive.controls.lib import equinox_camera_memory as cm
from openpilot.frogpilot.selfdrive.controls.lib.equinox_camera_memory import LOG, OFF, ON, CameraMemory, Memory, record

LA, LO = 37.5, 127.
COS = math.cos(math.radians(LA))
CAMERA = {1500.: (1, 50)}            # metres along the road: (type, limit)


def straight(x):
  """A road to the north: (north, east, heading) x metres along it."""
  return x, 0., 0.


def turns_off(x):
  """The same road, left by a right turn at 1300 m."""
  return (x, 0., 0.) if x < 1300. else (1300., x - 1300., 90.)


class Drive:
  def __init__(self, tmp_path, mode=LOG, memory=None):
    self.lines = []
    self.path = str(tmp_path / "places.jsonl")
    self.m = memory or CameraMemory(self.path, log=lambda line: self.lines.append(json.loads(line)), mode=mode)
    self.m.mode = mode
    self.t = 1000.

  def go(self, cameras=CAMERA, road=straight, v=15., to=1800., aside=0., back=False, **kw):
    """One drive at 10 Hz. kw: silent(x) -> values of the sample then; gps: False for none. Returns {x: out}."""
    silent, gps_on, hidden = kw.get("silent", lambda x: {}), kw.get("gps", True), kw.get("hidden", ())
    self.t += 1000.
    x, out = 0., {}
    while x < to:
      self.t += .1
      x += v * .1
      n, e, h = road(x - .2 * v)                         # the fix is .2 s old
      if back:
        n, h = to - n, (h + 180.) % 360.
      gps = SimpleNamespace(t=self.t, la=LA + n / cm.M_PER_DEG, lo=LO + (e + aside) / (cm.M_PER_DEG * COS), error=2., ok=gps_on, speed=v, bearing=h)
      ahead = sorted((at - x, c) for at, c in cameras.items() if 0. < at - x <= 600. and at not in hidden)
      dist, (kind, limit) = ahead[0] if ahead else (0., (0, 0))
      s = dict(t=self.t, when=int(self.t), v=v, gas=False, gps=gps, cam_type=kind, cam_limit=limit, cam_dist=int(dist), sec_dist=0, bump_dist=0,
               road_limit=50, age=.3, frozen=False, from_memory=False)
      quiet = silent(x)
      if quiet:
        s.update(cam_type=0, cam_limit=0, cam_dist=0, **quiet)
      self.m.update(SimpleNamespace(**s))
      out[round(x, 1)] = self.m.out
    return out

  def events(self, name):
    return [e for e in self.lines if e["event"] == name]


def frozen(x):
  return {"frozen": True}


def no_link(x):
  return {"age": -1.}


@pytest.mark.parametrize("silent", [frozen, no_link, lambda x: {"age": 7.}])
def test_a_camera_passed_before_is_there_when_the_phone_is_silent(tmp_path, silent):
  d = Drive(tmp_path)
  d.go()
  assert len(d.m.memory.cameras) == 1
  d.m.mode = ON
  out = d.go(silent=silent)
  assert all(o is None for x, o in out.items() if x < 890. or x > 1505.)
  shown = {x: o for x, o in out.items() if o is not None}
  assert len(shown) > 350 and {o[:2] for o in shown.values()} == {(1, 50)}
  assert all(abs(1500. - x - o[2]) < 5. for x, o in shown.items())
  assert d.events("used") == [{**d.events("used")[0], "limit": 50, "passed": True, "gas": False}]


def test_the_phones_part_for_cameras_is_silent_while_the_link_is_fine(tmp_path):
  d = Drive(tmp_path)
  d.go()
  d.m.mode = ON
  out = d.go(silent=lambda x: {"road_limit": 30})
  assert out[1300.5] is not None and out[1300.5][1] == 50


def test_only_log_says_nothing(tmp_path):
  d = Drive(tmp_path)
  d.go()
  assert not any(d.go(silent=frozen).values()) and d.events("used") == []


def test_while_the_phone_works_it_alone_counts(tmp_path):
  d = Drive(tmp_path)
  d.go()
  d.m.mode = ON
  assert not any(d.go().values()) and not any(d.go(hidden=(1500.,)).values())
  out = d.go(silent=lambda x: frozen(x) if x < 1200. else {})              # its data is back 300 m before the camera
  assert out[1195.5] is not None and all(o is None for x, o in out.items() if x > 1200.)


def test_it_is_compared_with_the_phone(tmp_path):
  d = Drive(tmp_path)
  d.go()
  assert d.events("camera") == []                                          # nothing was known
  d.go()
  e, = d.events("camera")
  assert (e["limit"], e["phone"], e["passed"], e["mode"]) == (50, 50, True, LOG) and abs(e["err"]) < 5.
  d.go({1500.: (1, 60)})
  assert d.events("camera")[-1]["phone"] == 60 and d.m.memory.cameras[0].limit == 60     # the newest limit counts
  d.go(silent=frozen)
  d.go(silent=lambda x: frozen(x) if 1200. < x < 1300. else {})
  assert len(d.events("camera")) == 2                                      # nothing to compare it with


def test_the_other_direction_another_road_and_a_turn_before_it(tmp_path):
  d = Drive(tmp_path)
  d.go()
  d.m.mode = ON
  assert not any(d.go(silent=frozen, back=True).values())
  assert not any(d.go(silent=frozen, aside=40.).values())
  out = d.go(silent=frozen, road=turns_off)
  assert out[1249.5] is not None and all(o is None for x, o in out.items() if x > 1300. + cm.ON_TRACK_M + 20.)
  assert d.events("used")[-1]["passed"] is False


def test_a_camera_the_phone_no_longer_shows_is_forgotten(tmp_path):
  d = Drive(tmp_path)
  d.go()
  d.go(hidden=(1500.,))
  assert len(d.m.memory.cameras) == 1 and d.events("camera")[-1]["phone"] is None
  d.go()
  d.go(hidden=(1500.,))
  assert len(d.m.memory.cameras) == 1                                      # not twice in a row
  d.go(hidden=(1500.,))
  assert d.m.memory.cameras == [] and len(d.events("forgot")) == 1
  again = Memory(d.path)
  again.load()
  assert again.cameras == []


def test_a_camera_not_reached_is_not_learned(tmp_path):
  d = Drive(tmp_path)
  d.go(road=turns_off, hidden=(), silent=lambda x: {"bump_dist": 0} if x > 1300. else {})
  assert d.m.memory.cameras == []


@pytest.mark.parametrize("camera", [(2, 80), (3, 80), (4, 80), (22, 10), (91, 50), (29, 0), (1, 10), (1, 130)])
def test_sections_bumps_and_things_without_a_limit_are_left_out(tmp_path, camera):
  d = Drive(tmp_path)
  d.go({1500.: camera})
  assert d.m.memory.cameras == []


def test_without_gps_nothing(tmp_path):
  d = Drive(tmp_path)
  d.go(gps=False)
  assert d.m.memory.cameras == []
  d.go()
  d.m.mode = ON
  assert not any(d.go(gps=False, silent=frozen).values())


def test_two_cameras_the_nearer_one_first(tmp_path):
  two = {1200.: (1, 60), 1500.: (76, 30)}
  d = Drive(tmp_path)
  d.go(two)
  assert len(d.m.memory.cameras) == 2
  d.m.mode = ON
  out = d.go(two, silent=frozen)
  assert out[1101.][1] == 60 and out[1300.5][:2] == (76, 30)


def test_the_file_is_kept_small_and_a_broken_line_is_left_out(tmp_path):
  d = Drive(tmp_path)
  for _ in range(4):
    d.go()
  with open(d.path) as f:
    assert len(f.read().splitlines()) == 1                                 # the same way again: nothing new
  with open(d.path, "a") as f:
    f.write('{"v":1}\n7\n{"v":1,"type":1,"limit":50,"trail":[[0,NaN,1,2],[40,1,1,2]]}\n{"v":1,"type":2,"limit":50,"trail":[[0,1,1,2],[40,1,1,2]]}\n{"v":1,"ty')
  m = Memory(d.path)
  m.load()
  assert len(m.cameras) == 1
  with open(d.path) as f:
    assert f.read().endswith("\n")


def test_a_gap_starts_anew(tmp_path):
  d = Drive(tmp_path)
  d.go(to=1490.)
  d.go({}, to=300.)                                                        # the next drive: the camera before was not passed
  assert d.m.memory.cameras == []


# *** the thread ***

class Messages:
  def __init__(self, fail=False):
    self.updated, self.recv_time, self.fail = {"equinoxNavi": True}, {"equinoxNavi": 1e12, "carState": 1e12}, fail

  def update(self, timeout):
    if self.fail:
      raise RuntimeError("gone")


def test_the_thread_gives_nothing_when_it_fails_or_is_late():
  cm._state = (1, 50, 100), 10.
  assert cm.state(10.2) == (1, 50, 100) and cm.state(11.) is None and cm.state(9.) is None
  cameras = CameraMemory(path=None)
  assert record(Messages(fail=True), "gpsLocation", cameras) == cm.ERRORS_MAX
  assert cm.state(cm.time.monotonic()) is None


def test_off_does_nothing():
  cameras = CameraMemory(path=None, mode=OFF)
  cameras.update = lambda s: 1 / 0
  assert record(Messages(), "gpsLocation", cameras, frames=3) == 0
  assert cm._state[0] is None


class Params(dict):
  def get(self, key, return_default=False):
    return super().get(key)


def test_the_setting(tmp_path, monkeypatch):
  monkeypatch.setattr(cm, "LOG_DIR", str(tmp_path))
  assert [cm.read_mode(Params(EquinoxCameraMemory=v)) for v in (0, 1, 2, 3, 7, "", "x", None)] == [OFF, LOG, ON, LOG, LOG, LOG, LOG, LOG]
  (tmp_path / "auto_switch.json").write_text('{"cameras": {"on": true, "gen": 2}}')
  assert cm.read_mode(Params(EquinoxCameraMemory=3)) == ON


def test_what_goes_into_the_message(monkeypatch):
  from openpilot.cereal import custom
  from openpilot.frogpilot.system import equinox_nda as nda
  server = SimpleNamespace(active=0, last_rx=0., last_updated=0., freeze=SimpleNamespace(wrong=lambda *a: False), values={})
  server.get_limit_val = lambda key, default=None: server.values.get(key, default)
  guide = SimpleNamespace(fill=lambda msg: None)

  def fill():
    msg = custom.EquinoxNavi.new_message()
    nda.fill_navi(msg, server, guide, None, 100.)
    return msg

  monkeypatch.setattr(nda, "camera_memory_state", lambda now: (76, 50, 320))
  msg = fill()
  assert (msg.camType, msg.camLimitSpeed, msg.camLimitSpeedLeftDist, msg.camFromMemory, msg.sdiDescr) == (76, 50, 320, True, "Remembered camera")
  for values in ({"cam_type": 1, "cam_limit_speed": 60, "cam_limit_speed_left_dist": 200}, {"section_left_dist": 900}, {"bump_dist": 60}):
    server.values = values
    msg = fill()
    assert not msg.camFromMemory and msg.camLimitSpeedLeftDist == values.get("cam_limit_speed_left_dist", 0)
  server.values = {}
  monkeypatch.setattr(nda, "camera_memory_state", lambda now: None)
  assert not fill().camFromMemory


TestEquinoxCameraMemory = pytest.collect(globals())
