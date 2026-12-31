from openpilot.frogpilot.controls.lib.equinox_navi_link import LIMIT_NONE_KPH, EquinoxNaviCameras
from openpilot.frogpilot.system.equinox_navi_freeze import FROZEN_M, LINK_TIMEOUT_S, TBT_NONE_M, NaviFreeze

DT = 0.05
PACKET_EVERY = 10   # calls: the phone sends twice a second
SECTION = {"latitude": 37.53, "longitude": 126.88, "nSdiDist": 8949, "nSdiBlockDist": 8949, "nGoPosDist": 6545, "nTBTDist": TBT_NONE_M}
NOTHING = {"nSdiDist": 0, "nSdiBlockDist": 0, "nGoPosDist": 0, "nTBTDist": TBT_NONE_M}


class Sim:
  def __init__(self):
    self.freeze, self.t, self.n, self.told = NaviFreeze(), 100., 0, []

  def drive(self, metres, v=15., packet=SECTION, moving=None):
    return self.run(metres / v, v, packet, moving)

  def run(self, seconds, v=15., packet=SECTION, moving=None):
    """moving: the key that follows the car's way, everything else in the packet stands still"""
    for _ in range(round(seconds / DT)):
      self.t += DT
      self.n += 1
      apilot = None
      if packet is not None and self.n % PACKET_EVERY == 0:
        apilot = dict(packet, carrotIndex=self.n, timestamp=self.t)
        if moving is not None:
          apilot[moving] = packet[moving] - self.t * v * (1e-5 if moving in ("latitude", "longitude") else 1.)
      change = self.freeze.update(self.t, apilot, v)
      if change:
        self.told.append(change)
    return self.told


def test_one_old_packet_again_and_again():
  s = Sim()
  assert s.drive(FROZEN_M - 20.) == [] and not s.freeze.frozen
  assert s.drive(6400.) == ["frozen"] and s.freeze.frozen   # once, though a counter and a clock in it go on
  assert s.run(1., moving="nGoPosDist") == ["frozen", "moving"] and not s.freeze.frozen


def test_any_moving_value_is_enough():
  for key in ("latitude", "longitude", "nSdiDist", "nSdiBlockDist", "nGoPosDist"):
    assert Sim().drive(5000., moving=key) == [], key


def test_standing_is_not_frozen():
  s = Sim()
  assert s.run(1800., v=0.) == []
  assert s.drive(FROZEN_M - 20.) == []


def test_nothing_to_judge():
  assert Sim().drive(5000., packet=NOTHING) == []
  assert Sim().drive(5000., packet={}) == []


def test_lost_link_is_not_frozen():
  s = Sim()
  s.run(5., moving="nGoPosDist")
  assert s.drive(5000., packet=None) == []
  s = Sim()
  s.drive(1000.)
  assert s.run(LINK_TIMEOUT_S + 1., packet=None) == ["frozen", "moving"]
  assert s.drive(FROZEN_M - 20.) == ["frozen", "moving"]    # the same packet after the loss: from the start again


def test_packets_that_cannot_be_read():
  f = NaviFreeze()
  assert not f.wrong(100., -1e9, 0)               # no phone yet
  assert not f.wrong(100., 99.9, 0)               # the app is still starting
  assert not f.wrong(100., 99.9, 95.)             # a hiccup
  assert f.wrong(100., 99.9, 90.)
  assert not f.wrong(100., 90., 90.)              # a lost link has its own message
  s = Sim()
  s.drive(1000.)
  assert s.freeze.wrong(s.t, s.t, s.t)            # readable, but one old packet


def cameras_run(c, t, seconds, told, frozen=False, cam=0, limit=LIMIT_NONE_KPH, linked=True, v=15.):
  for _ in range(round(seconds / 0.1)):
    t += 0.1
    r = c.update(t, linked, v, cam, 0, 0, limit, frozen)
    if r:
      told.append(r)
  return t


def test_the_message_comes_though_cameras_worked_before():
  c, told = EquinoxNaviCameras(), []
  t = cameras_run(c, 100., 20., told, cam=2)
  t = cameras_run(c, t, 540., told, frozen=True)
  assert told == ["frozen"]
  t = cameras_run(c, t, 5., told, cam=1)
  assert told == ["frozen", "cameras"]
  cameras_run(c, t, 5., told, frozen=True)
  assert told == ["frozen", "cameras", "frozen"]


def test_restarted_app_without_cameras_is_told():
  c, told = EquinoxNaviCameras(), []
  t = cameras_run(c, 100., 20., told, cam=2)
  t = cameras_run(c, t, 60., told, frozen=True)
  t = cameras_run(c, t, 15., told, linked=False)
  cameras_run(c, t, 100., told)
  assert told == ["frozen", "no_cameras"]
