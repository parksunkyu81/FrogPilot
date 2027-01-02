"""Equinox custom: the trip summary in P, its stars and its touches."""
import os

os.environ["RAYLIB_BACKEND"] = "headless"

import json
import tempfile

from types import SimpleNamespace as N
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.frogpilot.selfdrive.ui.lib import equinox_drive_rating as rating
from openpilot.frogpilot.selfdrive.ui.onroad import equinox_hud as eh, equinox_hud_draw as draw, equinox_trip_summary as ets
from openpilot.frogpilot.selfdrive.ui.tests.test_equinox_hud import Messages, toggles
from openpilot.selfdrive.ui.ui_state import ui_state

ROUTE = "0000004c--f6b74c3d9a"


class TestEquinoxTripSummary(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.folder = folder.name
    self.params = {"EquinoxFuelPrice": 1749, "CurrentRoute": ROUTE}
    self.summary = ets.TripSummary(N(get=lambda key, **_: self.params.get(key)), self.folder)
    self.sm, self.now = Messages(), 1000.
    self.sm["deviceState"].startedMonoTime = int(100e9)
    eq = self.sm["equinoxCarState"]
    eq.equinoxTripMovingTime, eq.equinoxTripDistance, eq.equinoxTripFuel, eq.equinoxTripFuelCutTime, eq.equinoxTripBrakes = 700., 8000., .5, 95., 6
    self.sm["carControl"].latActive = True
    self.gear("drive")

  def gear(self, name):
    self.sm["carState"].gearShifter = name

  def run_for(self, seconds, started=True):
    for _ in range(round(seconds * 10)):
      self.now += .1
      self.sm.at(self.now)
      self.summary.update(self.sm, self.now, toggles(), started, started)
    return self.summary.shown

  def test_it_comes_in_p_and_goes_in_any_other_gear(self):
    assert not self.run_for(5)
    self.gear("park")
    assert not self.run_for(.8)                   # a P only passed over
    assert self.run_for(1)
    self.gear("reverse")
    assert not self.run_for(.1)

  def test_not_before_setting_off_and_not_under_an_alert(self):
    self.gear("park")
    self.sm["equinoxCarState"].equinoxTripDistance = 20.
    assert not self.run_for(3)
    self.sm["equinoxCarState"].equinoxTripDistance = 200.
    assert self.run_for(1)
    self.sm["selfdriveState"].alertSize = "small"
    assert not self.run_for(.1)

  def test_it_stays_a_while_after_the_ignition(self):
    self.run_for(1)
    self.gear("park")
    self.run_for(.5)                              # usually switched off within seconds of P
    assert self.run_for(29, started=False)
    assert not self.run_for(2, started=False)
    assert not self.run_for(.2)                   # the next drive
    assert self.summary.trip.total_s > 0 and self.summary.openpilot_s < 1.

  def test_a_tap_takes_it_away_until_the_next_p(self):
    self.gear("park")
    assert self.run_for(2)
    self.summary.press(100, 100, True)
    assert not self.run_for(2)
    self.gear("drive")
    self.run_for(.2)
    self.gear("park")
    assert self.run_for(2)

  def test_stars(self):
    self.run_for(50)
    self.gear("park")
    self.run_for(2)
    assert not self.summary.rated                 # not long enough on openpilot
    self.gear("drive")
    self.run_for(20)
    self.gear("park")
    assert self.run_for(2) and self.summary.rated
    top = self.summary.heights()[2] + 50
    star = ets.PAD + ets.LABEL_W + 3.5 * ets.STAR_W
    self.summary.press(star, top, False)          # no longer in P: a tap like any other
    assert self.summary.stars == 0 and not self.summary.shown
    self.summary.dismissed = False
    assert self.run_for(.2)
    self.summary.press(star, top, True)
    assert self.summary.stars == 4 == rating.read(ROUTE, self.folder) and self.summary.shown
    self.summary.press(ets.PAD + 10, top, True)   # beside a star
    assert self.summary.stars == 4 and self.summary.shown
    self.summary.press(ets.W - ets.PAD - 10, top, True)
    assert self.summary.stars == 0 == rating.read(ROUTE, self.folder)
    with mock.patch.object(ets.equinox_drive_rating, "save", return_value=False):
      self.summary.press(star, top, True)
    assert self.summary.stars == 0 and self.summary.save_failed

  def test_rating_file(self):
    assert rating.read(ROUTE, self.folder) == 0 and not rating.save("", 3, 1., self.folder) and not rating.save(ROUTE, 6, 1., self.folder)
    assert rating.save(ROUTE, 2, 12.34, self.folder) and rating.save("other", 5, 1., self.folder) and rating.save(ROUTE, 3, 12.34, self.folder)
    path = os.path.join(self.folder, rating.RATINGS)
    with open(path, "a") as f:
      f.write(f'{{"route": "{ROUTE}", "stars": 1')        # cut off by a loss of power
    assert rating.read(ROUTE, self.folder) == 3
    assert rating.save(ROUTE, 4, 12.34, self.folder) and rating.read(ROUTE, self.folder) == 4
    with open(path) as f:                         # as equinox-custom's tools look for it
      assert f.read().split("\n")[1].startswith(f'{{"route": "{ROUTE}", "stars": 2, "time": ')

  def test_values(self):
    trip = ets.Trip(total_s=4000, moving_s=3571., distance_m=31200., fuel_l=2.3, fuel_cut_s=410., brakes=22)
    values = ets.trip_values(trip, 1749)
    assert values == ("1시간 6분", "6분", "1시간 0분", "31.2 km", "13.6 km/L", "4,023원(2.3 L)", "6분 50초(11%)", "7회")
    assert ets.trip_values(trip, 0)[5] == "--(2.3 L)" and ets.trip_values(ets.Trip(total_s=60, distance_m=100.), 0)[4:6] == ("--", "--")
    trip.dpf_s, trip.dpf_on, trip.dpf_left = 200., True, 6
    assert ets.trip_values(trip, 0)[8] == "약 6분 남음"
    trip.dpf_on = False
    assert ets.trip_values(trip, 0)[8] == "동작함(3분)"
    week = {"drives": 3, "total": 7200., "moving": 6000., "distance": 99000., "dpf": 0., "km_l": None, "won": 12345., "cut_pct": 9.6, "brakes_10km": 7.2}
    assert ets.period_values(week) == ("2시간 0분", "20분", "1시간 40분", "99.0 km", "--", "12,345원", "10%", "7회", "0분")
    assert ets.period_values({}) == ets.period_values({"drives": 0}) == ("--",) * 9

  def test_files_of_other_processes(self):
    path = os.path.join(self.folder, "a.json")
    file = ets.File(path)
    assert file.read() == {}
    for text, data in (('{"a": 1}', {"a": 1}), ("{", {}), ("[1, 2]", {}), ('{"a": 1234}', {"a": 1234})):
      with open(path, "w") as f:
        f.write(text)
      assert file.read() == data

  def test_all_of_it_fits(self):
    with open(os.path.join(self.folder, "auto_switch.json"), "w") as f:
      json.dump({"lines": [["제동 장소 기억", "켜짐", "on"], ["회전 기억", "기록만", "log"], ["카메라 기억", "끝남", "ended"]]}, f)
    self.sm["equinoxCarState"].equinoxTripDpfTime, self.sm["equinoxCarState"].equinoxDpfRegen = 300., 2
    self.run_for(70)
    self.gear("park")
    assert self.run_for(2)
    sprite = self.summary.picture(draw.Sheet(1., budget=1.))
    assert sprite.pixels.shape == (self.summary.heights()[-1], ets.W) and ets.MAX_H - 9 <= sprite.pixels.shape[0] <= ets.MAX_H

  def test_it_keeps_its_touches_from_the_screen_below(self):
    parked = eh.ParkedSummary()
    parked._summary = N(shown=True, update=mock.Mock(), heights=lambda: (0, 0, 0, 0, 700), press=mock.Mock(), in_park=lambda _: True)
    events = []

    def touch(x, y, slot=0, down=False, up=False):
      events[:] = [N(pos=N(x=x, y=y), slot=slot, left_pressed=down, left_released=up)]
      parked.update(N(x=0., y=0., width=2160., height=1080.), True)
      return len(events)
    rl = N(Rectangle=lambda x, y, w, h: N(x=x, y=y, width=w, height=h))
    with mock.patch.object(eh, "gui_app", N(mouse_events=events)), mock.patch.object(eh, "rl", rl), \
         mock.patch.object(ui_state, "started", True):
      assert touch(100, 900, down=True) == 1 == touch(100, 900, up=True)
      assert touch(1000, 900, down=True) == 0 == touch(100, 900) == touch(100, 900, up=True)
      parked._summary.press.assert_called_once()
      assert touch(1000, 900, slot=1) == 1        # a finger that came down elsewhere
      assert not parked._failed
