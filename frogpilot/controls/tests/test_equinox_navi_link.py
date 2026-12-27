from openpilot.frogpilot.controls.lib.equinox_navi_link import EquinoxNaviLink
from openpilot.frogpilot.system.equinox_navi_reconnect import FAILED, TRYING

DT = 0.1


class Sim:
  def __init__(self):
    self.link, self.t, self.packet, self.recv, self.told = EquinoxNaviLink(), 100., None, 0., []

  def run(self, seconds, phone=True, v=10., nda=True, restarted=False, retry=FAILED):
    for _ in range(round(seconds / DT)):
      self.t += DT
      if phone and nda:
        self.packet = self.t
      if nda:
        self.recv = self.t
        self.age = -1. if self.packet is None or restarted else self.t - self.packet
      r = self.link.update(self.t, self.recv, self.age if self.recv else 0., v, retry)
      if r:
        self.told.append(r)
    return self.told


def test_long_loss_and_return():
  s = Sim()
  s.run(20.)
  assert s.run(9., phone=False) == []
  assert s.run(280., phone=False) == ["lost"]   # once
  assert s.run(2., phone=True) == ["lost"]
  assert s.run(5., phone=True) == ["lost", "back"]


def test_short_drops_say_nothing():
  s = Sim()
  for _ in range(5):
    s.run(6., phone=True)
    s.run(8., phone=False)
  assert s.told == []


def test_never_linked_is_told_once():
  s = Sim()
  assert s.run(29., phone=False) == []
  assert s.run(200., phone=False) == ["none"]
  assert s.run(10., phone=True) == ["none", "linked"]
  assert s.run(20., phone=False) == ["none", "linked", "lost"]
  s = Sim()
  s.packet = 0.   # last packet from the drive before
  assert s.run(60., phone=False) == ["none"]


def test_linked_late_but_in_time_says_nothing():
  s = Sim()
  s.run(28., phone=False)
  assert s.run(60., phone=True) == []


def test_waits_for_the_retry():
  s = Sim()
  s.run(20.)
  assert s.run(25., phone=False, retry=TRYING) == []
  assert s.run(1., phone=False, retry=FAILED) == ["lost"]
  s = Sim()
  s.run(20.)
  assert s.run(25., phone=False, retry=TRYING) == []
  assert s.run(20., phone=True) == []              # the retry worked: not a word
  assert s.run(39., phone=False, retry=TRYING) == []
  assert s.run(2., phone=False, retry=TRYING) == ["lost"]   # not for ever


def test_loss_while_standing_waits_for_moving():
  s = Sim()
  s.run(5.)
  assert s.run(30., phone=False, v=0.) == []
  assert s.run(1., phone=False, v=3.) == ["lost"]


def test_receiver_stopped_or_restarted():
  s = Sim()
  s.run(5.)
  assert s.run(12., nda=False) == ["lost"]
  s = Sim()
  s.run(5.)
  assert s.run(12., phone=False, restarted=True) == ["lost"]


def test_no_message_at_all():
  s = Sim()
  assert s.run(29., nda=False) == []
  assert s.run(30., nda=False) == ["none"]


def test_flapping_return_does_not_repeat():
  s = Sim()
  s.run(5.)
  s.run(15., phone=False)
  for _ in range(4):
    s.run(1., phone=True)
    s.run(12., phone=False)
  assert s.told == ["lost"]
