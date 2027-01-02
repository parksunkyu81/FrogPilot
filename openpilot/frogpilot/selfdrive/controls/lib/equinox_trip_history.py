"""Equinox custom: one line for every drive, and what they come to by week and by month.

The trip summary (equinox_trip.py) starts at zero with every ignition on. Here its totals are kept, for the columns 이번 주 and 이번 달 of the
summary in P (equinox_trip_summary.py). The files are equinox-custom's: what it wrote goes on here, and its PC replay reads what is written here.

Files in /data/log/equinox:

  trips.jsonl       one line per drive; while a drive goes on it gets a newer line every minute, and the last one counts
  trip_totals.json  the sums, for the screen

It runs as a thread of frogpilotd, which runs with the ignition off, too. It is not a process of its own: openpilot refuses to engage
while a managed process that should run does not (processNotRunning). If the thread stops, the screens show only this drive.

The comma 3 has no clock of its own: until GPS or the network sets the time, about a minute into a drive, it is July 2025 (34 of the 81 drives of
2026-12-16..29 began so). The start is worked out anew with every line, so it is right as soon as the clock is. A drive that ends before
gets the time of the drive before it.
"""
import datetime
import json
import os
import time

from opendbc.car.structs import car

GearShifter = car.CarState.GearShifter

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
TRIPS = "trips.jsonl"
TOTALS = "trip_totals.json"

MIN_DISTANCE = 50.0   # m: less is no drive (MIN_DISTANCE_M in equinox_trip_summary.py)
MIN_FUEL = 0.005      # L: less is not known (MIN_FUEL_L there)
SAVE_EVERY = 60.0     # s
DAYS = 7              # on the home screen
RECENT = 40 * 86400   # s: this month, last week and the last days are all within it

NUMBERS = ("start", "total", "moving", "distance", "fuel", "cut", "dpf", "brakes", "price")


# *** sums ***

def period_of(start, kind):
  """The first day of the week (Monday) or month a drive is in, or its day. Local time."""
  day = datetime.date.fromtimestamp(start)
  if kind == "week":
    return day - datetime.timedelta(days=day.weekday())
  return day.replace(day=1) if kind == "month" else day


def last_price(drives):
  """What the newest drive that knows a fuel price had, 0 when none does."""
  return next((d["price"] for d in sorted(drives, key=lambda d: d["start"], reverse=True) if d["price"] > 0), 0)


def total(drives, price=0):
  """price: won per liter for the drives that do not know theirs."""
  out = {"drives": len(drives), **{k: sum(d[k] for d in drives) for k in ("total", "moving", "distance", "fuel", "cut", "dpf", "brakes")}}
  known = [d for d in drives if d["fuel"] >= MIN_FUEL]
  fuel, km = sum(d["fuel"] for d in known), out["distance"] / 1000
  priced = all(d["price"] or price for d in known)
  out["km_l"] = sum(d["distance"] for d in known) / 1000 / fuel if known else None
  out["won"] = sum(d["fuel"] * (d["price"] or price) for d in known) if known and priced else None
  out["cut_pct"] = 100 * out["cut"] / out["moving"] if out["moving"] > 0 else None
  out["brakes_10km"] = 10 * out["brakes"] / km if km > 0 else None
  return {k: round(v, 3) if isinstance(v, float) else v for k, v in out.items()}


def groups(drives, kind, price=0):
  """[{"from": "2026-12-28", ...total}], the newest first. Only the days, weeks or months with a drive."""
  found = {}
  for d in drives:
    found.setdefault(period_of(d["start"], kind), []).append(d)
  return [{"from": day.isoformat(), **total(some, price)} for day, some in sorted(found.items(), reverse=True)]


def totals(drives, now, price=0):
  """For the comma 3's screens. Before the clock is set, now is when the newest drive was."""
  now = max([now, *(d["start"] for d in drives)])
  drives = [d for d in drives if d["start"] > now - RECENT]
  today, week = period_of(now, "day"), period_of(now, "week")
  by = {kind: {g["from"]: g for g in groups(drives, kind, price)} for kind in ("day", "week", "month")}
  none = total([])
  days = [(today - datetime.timedelta(days=n)).isoformat() for n in reversed(range(DAYS))]
  return {"week": by["week"].get(week.isoformat(), none), "month": by["month"].get(period_of(now, "month").isoformat(), none),
          "last_week": by["week"].get((week - datetime.timedelta(days=7)).isoformat(), none),
          "days": [{"day": int(day[-2:]), "km_l": by["day"].get(day, none)["km_l"]} for day in days]}


# *** the file ***

def parse(lines):
  """{route: drive}. A line cut off by a loss of power is left out."""
  found = {}
  for line in lines:
    try:
      d = json.loads(line)
      found[str(d["route"])] = {"route": str(d["route"]), **{k: d[k] + 0 for k in NUMBERS}}
    except (ValueError, KeyError, TypeError):
      continue
  return found


class TripHistory:
  def __init__(self, folder=LOG_DIR):
    self.path, self.totals_path = os.path.join(folder, TRIPS), os.path.join(folder, TOTALS)
    self.drives = {}
    self.stamp = self.shown = None

  def _stamp(self):
    try:
      s = os.stat(self.path)
      return s.st_mtime_ns, s.st_size
    except OSError:
      return None

  def load(self):
    """Reads it again only if someone else wrote to it: the PC adds the drives from before this file (trip.py --to-car)."""
    stamp = self._stamp()
    if stamp != self.stamp:
      self.drives = {}
      if stamp is not None:
        with open(self.path, encoding="utf8", errors="replace") as f:
          self.drives = parse(f)
      self.stamp = stamp

  def save(self, drive):
    self.load()
    others = [d["start"] for route, d in self.drives.items() if route != drive["route"]]
    drive = drive | {"start": round(max([drive["start"], *others]))}
    os.makedirs(os.path.dirname(self.path), exist_ok=True)
    # In front of the line, too: the one before may have been cut off
    with open(self.path, "a", encoding="utf8") as f:
      f.write("\n" + json.dumps(drive) + "\n")
      f.flush()
      os.fsync(f.fileno())
    self.drives[drive["route"]] = drive
    self.stamp = self._stamp()

  def tidy(self):
    """One line per drive again."""
    self.load()
    if self.drives:
      self._replace(self.path, "".join(json.dumps(d) + "\n" for d in sorted(self.drives.values(), key=lambda d: d["start"])))
      self.stamp = self._stamp()

  def show(self, now, price):
    self.load()
    text = json.dumps(totals(list(self.drives.values()), now, price or last_price(self.drives.values())))
    if text != self.shown or not os.path.exists(self.totals_path):
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      self._replace(self.totals_path, text)
      self.shown = text

  @staticmethod
  def _replace(path, text):
    with open(path + ".tmp", "w", encoding="utf8") as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    os.replace(path + ".tmp", path)


# *** in the car ***

class Recorder:
  """update() about once a second."""
  def __init__(self, history):
    self.history = history
    self.drive = None        # as it is now
    self.saved_at = None
    self.parked = False
    self.shown_at = None

  def update(self, now, wall, started_at, trip, parked, route, price):
    """now, started_at: time.monotonic(), started_at None with the ignition off. trip: equinoxCarState, None without a new one."""
    if started_at is None:
      if self.drive is not None:
        self._save(now)
        self.history.tidy()
        self.drive = None
        self.shown_at = None
      self.parked = False
    elif trip is not None and trip.equinoxTripDistance >= MIN_DISTANCE and route:
      if self.drive is not None and self.drive["route"] != route:
        self._save(now)
        self.saved_at = None
      self.drive = {"route": route, "start": wall - (now - started_at), "total": round(now - started_at, 1), "moving": round(trip.equinoxTripMovingTime, 1),
                    "distance": round(trip.equinoxTripDistance, 1), "fuel": round(trip.equinoxTripFuel, 5), "cut": round(trip.equinoxTripFuelCutTime, 1),
                    "dpf": round(trip.equinoxTripDpfTime, 1), "brakes": trip.equinoxTripBrakes, "price": price}
      # At once in P: the summary comes up there
      if self.saved_at is None or now - self.saved_at >= SAVE_EVERY or parked and not self.parked:
        self._save(now)
        self.shown_at = None
      self.parked = parked
    if self.shown_at is None or now - self.shown_at >= SAVE_EVERY:       # with the ignition off a new day or week begins, too
      self.history.show(wall, price)
      self.shown_at = now

  def _save(self, now):
    self.history.save(self.drive)
    self.saved_at = now


def run(sm, params, for_car):
  """sm: frogpilotd's own, which it keeps up to date. for_car(): this is the car with the pedal."""
  from openpilot.common.swaglog import cloudlog
  recorder = Recorder(TripHistory())
  while True:
    time.sleep(1)
    try:
      if not for_car():
        continue
      now, state = time.monotonic(), sm["deviceState"]
      started_at = state.startedMonoTime * 1e-9 if state.started and state.startedMonoTime > 0 else None
      # Not what is left of the drive before
      fresh = started_at is not None and sm.recv_time["equinoxCarState"] > started_at and now - sm.recv_time["equinoxCarState"] < 1
      time.tzset()           # timed sets the time zone while this runs
      recorder.update(now, time.time(), started_at, sm["equinoxCarState"] if fresh else None, sm["carState"].gearShifter == GearShifter.park,
                      params.get("CurrentRoute") or "", params.get("EquinoxFuelPrice", return_default=True) or 0)
    except Exception:
      cloudlog.exception("equinox_trip_history")
      time.sleep(30)
