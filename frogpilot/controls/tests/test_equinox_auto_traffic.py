"""Equinox custom: Traffic goes on in a jam and off after it by itself (docs/equinox/auto_traffic_design.md)."""
import json

import pytest

from openpilot.frogpilot.controls.lib import equinox_auto_traffic as at

STANDARD, RELAXED = at.STANDARD, at.RELAXED
WALL = at.CLOCK_VALID + 86400.
STALE = 1751465100.  # the comma 3's clock at most starts: July 2025


class Car:
  def __init__(self, tmp_path, traffic=False, state=None, wall=WALL):
    self.path = tmp_path / at.STATE
    if state is not None:
      self.path.write_text(state if isinstance(state, str) else json.dumps(state))
    self.saved = []
    self.auto = at.EquinoxAutoTraffic(traffic, str(self.path), save=lambda path, seen, back: self.saved.append((seen, back)))
    self.now, self.wall = 50., wall
    self.personality = STANDARD
    self.changes = []

  def step(self, kph, lead=True, parked=False, dt=.5):
    self.now += dt
    self.wall += dt
    reason = self.auto.update(self.now, self.wall, kph / 3.6, parked, lead, self.personality)
    if reason:
      self.changes.append(reason)
      if not self.auto.traffic and self.auto.back is not None:  # as the card does
        self.personality = self.auto.back
    return reason

  def drive(self, kph, seconds, **kwargs):
    for _ in range(int(seconds * 2)):
      self.step(kph, **kwargs)

  def crawl(self, minutes, **kwargs):
    """20 s at a stop, 20 s at 15 km/h"""
    for _ in range(int(minutes * 1.5)):
      self.drive(0., 20, **kwargs)
      self.drive(15., 20, **kwargs)

  def tap_to_traffic(self):
    """Standard, Relaxed, Traffic on the tile, 0.6 s apart as on 2026-12-31"""
    self.personality = RELAXED
    self.step(10.)
    self.auto.driver(self.now + .1, True)


def test_on_in_a_jam_and_off_after_it(tmp_path):
  car = Car(tmp_path)
  car.crawl(3.9)
  assert not car.auto.traffic
  car.crawl(2)
  assert car.auto.traffic and car.changes == [at.JAM]
  car.drive(50., 60)
  assert car.auto.traffic
  car.drive(50., 60)
  assert not car.auto.traffic and car.changes == [at.JAM, at.CLEAR]
  assert car.personality == STANDARD
  car.crawl(6)
  assert car.auto.traffic            # the next jam


@pytest.mark.parametrize("personality", [STANDARD, RELAXED])
def test_the_step_from_before_comes_back(tmp_path, personality):
  car = Car(tmp_path)
  car.personality = personality
  car.crawl(6)
  car.drive(50., 150)
  assert car.changes == [at.JAM, at.CLEAR] and car.personality == personality


def test_no_jam(tmp_path):
  car = Car(tmp_path)
  car.crawl(10, lead=False)          # nobody ahead
  car.drive(0., 600)                 # one long stop
  for _ in range(20):                # red lights
    car.drive(0., 40)
    car.drive(50., 40)
  assert car.changes == []


def test_parked_time_does_not_count(tmp_path):
  car = Car(tmp_path)
  car.crawl(2)
  samples = len(car.auto.kph)
  car.drive(0., 900, parked=True)
  assert len(car.auto.kph) == samples and car.changes == []


def test_off_by_hand_holds_for_this_jam(tmp_path):
  car = Car(tmp_path)
  car.crawl(6)
  car.auto.driver(car.now, False)
  assert car.auto.reason == at.DRIVER
  car.crawl(20)
  assert car.changes == [at.JAM]
  car.drive(50., 150)                # over
  car.crawl(6)
  assert car.changes == [at.JAM, at.JAM]


def test_on_by_hand_ends_with_the_jam(tmp_path):
  car = Car(tmp_path)
  car.drive(10., 60)
  car.tap_to_traffic()
  car.crawl(3)
  assert car.auto.traffic and car.changes == []
  car.drive(50., 150)
  assert car.changes == [at.CLEAR]
  assert car.personality == STANDARD  # not Relaxed, which was only on the way


def test_relaxed_held_for_long_is_the_step_from_before(tmp_path):
  car = Car(tmp_path)
  car.personality = RELAXED
  car.drive(10., 60)
  car.auto.driver(car.now, True)
  assert car.auto.back == RELAXED


def test_on_by_hand_on_a_free_road_stays(tmp_path):
  car = Car(tmp_path)
  car.drive(80., 200)
  car.auto.driver(car.now, True)
  car.drive(80., 1200)
  assert car.auto.traffic and car.changes == []
  car.crawl(3)
  car.drive(80., 150)
  assert car.changes == [at.CLEAR]


@pytest.mark.parametrize("minutes, stays", [(5, True), (29, True), (31, False), (95, False)])
@pytest.mark.parametrize("clock_after", [0, 30])
def test_new_drive(tmp_path, minutes, stays, clock_after):
  seen = WALL - minutes * 60.
  car = Car(tmp_path, traffic=True, state={"seen": seen, "back": STANDARD}, wall=STALE if clock_after else WALL)
  car.personality = RELAXED
  car.drive(0., clock_after or 1)
  if clock_after:
    assert car.auto.traffic and car.changes == [] and car.saved == []  # the clock is still wrong
    car.wall = WALL + clock_after
    car.step(0.)
  assert car.auto.traffic == stays
  assert car.changes == ([] if stays else [at.NEW_DRIVE])
  assert car.personality == (RELAXED if stays else STANDARD)
  # an hour of the same drive later it is not a new one
  car.drive(10., 3600)
  assert car.changes == ([] if stays else [at.NEW_DRIVE])


def test_the_time_before_the_clock_was_set_is_not_time_off(tmp_path):
  car = Car(tmp_path, traffic=True, state={"seen": WALL - 20 * 60., "back": STANDARD}, wall=STALE)
  car.drive(10., 900)
  car.wall = WALL + 900.
  car.step(10.)
  assert car.auto.traffic and car.changes == []


def test_a_tap_comes_before_the_new_drive(tmp_path):
  car = Car(tmp_path, traffic=True, state={"seen": WALL - 7200., "back": STANDARD}, wall=STALE)
  car.drive(0., 5)
  car.auto.driver(car.now, False)
  car.auto.driver(car.now, True)
  car.wall = WALL
  car.drive(0., 5)
  assert car.auto.traffic and car.changes == []


@pytest.mark.parametrize("state", [None, "", "{", "[]", "{}", '{"seen": "x"}', {"seen": None, "back": 7}])
def test_without_a_readable_state_traffic_stays(tmp_path, state):
  car = Car(tmp_path, traffic=True, state=state)
  car.drive(0., 5)
  assert car.auto.traffic and car.changes == [] and car.auto.back is None


def test_saves_once_a_minute_only_in_traffic(tmp_path):
  car = Car(tmp_path)
  car.drive(10., 300)
  assert car.saved == []
  car.tap_to_traffic()
  car.drive(10., 300)
  assert 5 <= len(car.saved) <= 6 and {back for _, back in car.saved} == {STANDARD}
  assert car.wall - car.saved[-1][0] <= at.SAVE_S


def test_state_file(tmp_path, monkeypatch):
  path = str(tmp_path / "log" / at.STATE)
  monkeypatch.setattr(at.threading, "Thread", lambda target, daemon: type("T", (), {"start": staticmethod(target)}))
  at.write_state(path, WALL, RELAXED)
  assert at.read_state(path) == (WALL, RELAXED)


def test_every_change_has_a_text():
  for reason in (at.JAM, at.CLEAR, at.NEW_DRIVE):
    assert all(at.notice(reason))
  assert at.notice(at.DRIVER) == ("", "")
