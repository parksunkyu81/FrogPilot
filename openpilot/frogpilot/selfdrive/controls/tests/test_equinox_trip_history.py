import datetime
import json
import os
import tempfile

from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase

from openpilot.frogpilot.selfdrive.controls.lib.equinox_trip_history import SAVE_EVERY, Recorder, TripHistory, groups, total, totals


def at(day, hour=12, month=12, year=2026):
  return datetime.datetime(year, month, day, hour).timestamp()


def drive(route, start, km=10.0, fuel=1.0, price=1785, **kw):
  return {"route": route, "start": start, "total": 1200.0, "moving": 1000.0, "distance": km * 1000, "fuel": fuel, "cut": 100.0, "dpf": 0.0, "brakes": 20,
          "price": price} | kw


def trip(km, brakes=0, fuel=0.5):
  return SimpleNamespace(equinoxTripDistance=km * 1000, equinoxTripMovingTime=600.0, equinoxTripFuel=fuel, equinoxTripFuelCutTime=60.0, equinoxTripDpfTime=0.0,
                         equinoxTripBrakes=brakes)


def lines(history):
  with open(history.path) as f:
    return [json.loads(line) for line in f if line.strip()]


def shown(history):
  with open(history.totals_path) as f:
    return json.load(f)


class TestEquinoxTripHistory(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.history = TripHistory(os.path.join(folder.name, "equinox"))

  def test_total(self):
    t = total([drive("a", 0, km=10, fuel=1.0), drive("b", 0, km=30, fuel=1.0, price=0)], price=2000)
    assert (t["drives"], t["km_l"], t["won"], t["cut_pct"], t["brakes_10km"]) == (2, 20, 3785, 10, 10)

  def test_a_drive_without_fuel_counts_neither_way_and_no_price_is_no_cost(self):
    t = total([drive("a", 0, km=10, fuel=1.0, price=0), drive("b", 0, km=30, fuel=0.0)])
    assert (t["distance"], t["km_l"], t["won"]) == (40000, 10, None)
    assert total([])["km_l"] is None

  def test_weeks_begin_on_monday(self):
    found = groups([drive("a", at(27)), drive("b", at(28, 0)), drive("c", at(29))], "week")
    assert [(g["from"], g["drives"]) for g in found] == [("2026-12-28", 2), ("2026-12-21", 1)]

  def test_totals_over_new_year(self):
    t = totals([drive("a", at(31)), drive("b", at(1, year=2027, month=1)), drive("c", at(24))], at(2, year=2027, month=1))
    assert (t["week"]["drives"], t["last_week"]["drives"], t["month"]["drives"]) == (2, 1, 1)
    assert [d["day"] for d in t["days"]] == [27, 28, 29, 30, 31, 1, 2]
    assert [d["km_l"] for d in t["days"]] == [None, None, None, None, 10, 10, None]

  def test_one_drive_from_start_to_ignition_off(self):
    r = Recorder(self.history)
    wall = at(29) - 1000
    r.update(1000, wall + 1000, 990, trip(0.01), False, "a", 1785)
    assert not self.history.drives                          # not set off yet
    for s in range(1001, 1200):
      r.update(s, wall + s, 990, trip((s - 1000) / 100, brakes=3), False, "a", 1785)
    assert len(lines(self.history)) == 1 + (1199 - 1005) // SAVE_EVERY
    r.update(1200, wall + 1200, 990, trip(2.1, brakes=4), True, "a", 1785)
    assert shown(self.history)["week"]["distance"] == 2100   # at once in P
    r.update(1203, wall + 1203, None, None, False, "", 1785)
    d, = lines(self.history)
    assert (d["route"], d["start"], d["distance"], d["brakes"], d["total"]) == ("a", wall + 990, 2100, 4, 210)
    r.update(1204, wall + 1204, None, None, False, "", 1785)
    assert len(lines(self.history)) == 1

  def test_the_clock_is_set_during_the_drive(self):
    self.history.save(drive("old", at(28)))
    r = Recorder(self.history)
    wrong = at(2, year=2025, month=7)
    r.update(100, wrong, 90, trip(1), False, "a", 0)
    assert self.history.drives["a"]["start"] == at(28)       # not before the drive before
    assert shown(self.history)["week"]["drives"] == 2        # nor is July 2025 this week
    r.update(100 + SAVE_EVERY, at(29), 90, trip(2), False, "a", 0)
    assert self.history.drives["a"]["start"] == at(29) - 10 - SAVE_EVERY

  def test_a_new_week_begins_with_the_ignition_off(self):
    self.history.save(drive("a", at(27)))
    r = Recorder(self.history)
    r.update(0, at(27, 23), None, None, False, "", 0)
    assert shown(self.history)["week"]["drives"] == 1
    r.update(3600 * 2, at(28, 1), None, None, False, "", 0)
    assert (shown(self.history)["week"]["drives"], shown(self.history)["last_week"]["drives"]) == (0, 1)

  def test_after_a_loss_of_power_the_last_whole_line_counts(self):
    self.history.save(drive("a", at(28), km=1))
    self.history.save(drive("a", at(28), km=2))
    with open(self.history.path, "a") as f:
      f.write('{"route": "a", "start": 17')
    again = TripHistory(self.history.path.rsplit("trips.jsonl", 1)[0])
    again.save(drive("b", at(29)))
    again = TripHistory(self.history.path.rsplit("trips.jsonl", 1)[0])
    again.tidy()
    assert [(d["route"], d["distance"]) for d in lines(again)] == [("a", 2000), ("b", 10000)]

  def test_what_the_pc_adds_is_kept(self):
    self.history.save(drive("b", at(29)))
    with open(self.history.path, "a") as f:
      f.write(json.dumps(drive("a", at(28))) + "\n")
    self.history.save(drive("c", at(30)))
    self.history.tidy()
    assert [d["route"] for d in lines(self.history)] == ["a", "b", "c"]
