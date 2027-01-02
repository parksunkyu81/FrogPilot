"""Equinox custom: 운행 요약, this drive beside this week and this month, while the car is in P and for 30 s after the ignition goes off.

From equinox-custom's equinox_trip_summary.cc. Gone at once in any other gear, under an alert, or with a tap until the next P. Below the rows the
driver can rate the drive with 1 to 5 stars: only after some driving on openpilot, and never asked for with a sound. Not touched, the drive stays
not rated. Nothing here needs raylib: equinox_hud.py puts it up. All numbers are the comma 3's own pixels.
"""
import json
import math
import os

from dataclasses import dataclass

from openpilot.frogpilot.selfdrive.controls.lib.equinox_trip_history import LOG_DIR, TOTALS
from openpilot.frogpilot.selfdrive.ui.lib import equinox_drive_rating
from openpilot.frogpilot.selfdrive.ui.lib.equinox_canvas import fit, middle
from openpilot.frogpilot.selfdrive.ui.onroad.equinox_hud_draw import Box, dpf_left
from openpilot.frogpilot.selfdrive.ui.onroad.equinox_hud_state import clamp, is_fresh, rounded

PAD, LABEL_W, TRIP_W, PERIOD_W = 30, 240, 310, 230
W = 2 * PAD + LABEL_W + TRIP_W + 2 * PERIOD_W
HEAD_H, COLUMN_H, ROW_H, LINE_H, NOTICE_H, RATING_H = 72, 52, 70, 44, 68, 108
STAR_W, CLEAR_W = 120, 150
ROWS = "총 운행 시간", "정지 시간", "운행 시간", "주행 거리", "연비", "연료비", "퓨얼컷", "브레이크 /10km", "DPF 재생"
MAX_H = HEAD_H + COLUMN_H + len(ROWS) * ROW_H

PARK_DELAY_S = 1.                 # not for a P that is only passed over
AFTER_OFF_S = 30.
MIN_DISTANCE_M, MIN_FUEL_L = 50., .005
RATE_DISTANCE_M, RATE_OPENPILOT_S = 1000., 60.
READ_EVERY_S = 1.

WHITE, GREY, LIGHT = (255, 255, 255), (201, 206, 211), (225, 228, 231)
GREEN, AMBER, ORANGE, GOLD = (124, 255, 124), (255, 185, 15), (255, 150, 30), (255, 196, 0)
VALUE_COLORS = WHITE, AMBER, GREEN, WHITE, WHITE, WHITE, GREEN, WHITE, ORANGE


@dataclass
class Trip:
  total_s: int = 0                # since the ignition came on
  moving_s: float = 0.
  distance_m: float = 0.
  fuel_l: float = 0.
  fuel_cut_s: float = 0.
  brakes: int = 0
  dpf_s: float = 0.
  dpf_on: bool = False
  dpf_left: int = -1


def minutes_text(minutes):
  return f"{minutes}분" if minutes < 60 else f"{minutes // 60}시간 {minutes % 60}분"


def cut_text(seconds):
  return minutes_text(seconds // 60) if seconds >= 600 else f"{seconds}초" if seconds < 60 else f"{seconds // 60}분 {seconds % 60}초"


def percent(part):
  return clamp(rounded(part), 0, 99)


def trip_values(t, won_per_liter):
  """The last row only after a regeneration. Whole minutes that add up: stopped is what the other two leave."""
  total = t.total_s // 60
  moving = min(total, rounded(t.moving_s / 60.))
  known = t.fuel_l >= MIN_FUEL_L
  cost = f"{rounded(t.fuel_l * won_per_liter):,}원" if won_per_liter > 0 else "--"
  values = [minutes_text(total), minutes_text(total - moving), minutes_text(moving), f"{t.distance_m / 1000.:.1f} km",
            f"{t.distance_m / 1000. / t.fuel_l:.1f} km/L" if known else "--", f"{cost}({t.fuel_l:.1f} L)" if known else "--",
            f"{cut_text(int(t.fuel_cut_s))}({percent(100. * t.fuel_cut_s / t.moving_s) if t.moving_s > 0. else 0}%)",
            f"{rounded(10000. * t.brakes / t.distance_m):,}회" if t.distance_m > 0. else "--"]
  if t.dpf_s > 0.:
    minutes = int(t.dpf_s / 60.)
    values.append(dpf_left(t.dpf_left) if t.dpf_on else f"동작함({minutes_text(minutes) if minutes > 0 else '1분 미만'})")
  return tuple(values)


def period_values(p):
  """p: a week or a month of trip_totals.json. None in it is unknown."""
  if not p or not p.get("drives"):
    return ("--",) * len(ROWS)
  total = int(p["total"] / 60.)
  moving = min(total, rounded(p["moving"] / 60.))
  km = p["distance"] / 1000.

  def text(key, form):
    return "--" if p.get(key) is None else form(p[key])
  return (minutes_text(total), minutes_text(total - moving), minutes_text(moving), f"{km:.1f} km" if km < 100. else f"{km:.0f} km",
          text("km_l", lambda v: f"{v:.1f} km/L"), text("won", lambda v: f"{rounded(v):,}원"), text("cut_pct", lambda v: f"{percent(v)}%"),
          text("brakes_10km", lambda v: f"{rounded(v):,}회"), minutes_text(int(p["dpf"] / 60.)))


class File:
  """A JSON file that another process writes, read again when it has changed."""

  def __init__(self, path):
    self.path, self.stamp, self.data = path, -1, {}

  def read(self):
    try:
      s = os.stat(self.path)
      stamp = s.st_mtime_ns, s.st_size
    except OSError:
      stamp = None
    if stamp != self.stamp:
      self.stamp, self.data = stamp, {}
      if stamp is not None:
        try:
          with open(self.path, encoding="utf8") as f:
            data = json.load(f)
          self.data = data if isinstance(data, dict) else {}
        except (OSError, ValueError):
          pass
    return self.data


class TripSummary:
  def __init__(self, params, folder=LOG_DIR):
    self.params, self.folder = params, folder
    self.totals, self.auto = File(os.path.join(folder, TOTALS)), File(os.path.join(folder, "auto_switch.json"))
    self.shown = False
    self.was_started = self.enabled = False
    self.off_t = self.read_t = None
    self.week = self.month = ("--",) * len(ROWS)
    self.lines = ()
    self.price = 0
    self._new_drive()

  def _new_drive(self):
    self.trip = Trip()
    self.parked = self.dismissed = self.save_failed = False
    self.park_t = self.last_t = None
    self.openpilot_s = 0.         # moving with openpilot steering or on the pedal
    self.route, self.stars = "", 0

  def update(self, sm, now, toggles, started, car_seen):
    """car_seen: carState has come since the ignition."""
    up = False
    if started:
      if not self.was_started:
        self._new_drive()
      self.off_t = None
      self.enabled = bool(getattr(toggles, "equinox_hud", False))
      if car_seen and is_fresh(sm, "equinoxCarState", now):
        self._read_car(sm, now)
      self.last_t = now
      up = self.parked and now - self.park_t >= PARK_DELAY_S and sm["selfdriveState"].alertSize == "none"
    else:
      if self.was_started:
        self.off_t = now
      self.trip.dpf_on = False
      up = self.parked and self.off_t is not None and now - self.off_t < AFTER_OFF_S
    self.was_started = started
    up = bool(up and self.enabled and not self.dismissed and self.trip.distance_m >= MIN_DISTANCE_M)
    if up:
      self._prepare(now)
    self.shown = up

  def _read_car(self, sm, now):
    CS, eq, CC, t = sm["carState"], sm["equinoxCarState"], sm["carControl"], self.trip
    t.moving_s, t.distance_m, t.fuel_l, t.fuel_cut_s = eq.equinoxTripMovingTime, eq.equinoxTripDistance, eq.equinoxTripFuel, eq.equinoxTripFuelCutTime
    t.brakes, t.dpf_s, t.dpf_on, t.dpf_left = eq.equinoxTripBrakes, eq.equinoxTripDpfTime, eq.equinoxDpfRegen == 2, eq.equinoxDpfRegenLeft
    since = sm["deviceState"].startedMonoTime * 1e-9        # hardwared's time.monotonic(), 0 while offroad
    if 0. < since < now:
      t.total_s = int(now - since)
    if self.last_t is not None and not CS.standstill and (CC.latActive or CC.longActive):
      self.openpilot_s += min(now - self.last_t, 1.)
    parked = self.in_park(sm)
    if parked and not self.parked:
      self.park_t = now
    if not parked:
      self.dismissed = False
    self.parked = parked

  @staticmethod
  def in_park(sm):
    return sm["carState"].gearShifter == "park"

  def _prepare(self, now):
    if not self.shown:            # once per showing: the price is only changed in the settings
      self.price = self.params.get("EquinoxFuelPrice", return_default=True) or 0
      self.route = self.params.get("CurrentRoute") or self.route            # kept after the ignition goes off, until the next drive
      self.stars = equinox_drive_rating.read(self.route, self.folder)
      self.save_failed = False
    if not self.shown or now - self.read_t >= READ_EVERY_S:
      self.read_t = now           # the car writes them anew as it comes into P
      totals, auto = self.totals.read(), self.auto.read()
      self.week, self.month = period_values(totals.get("week")), period_values(totals.get("month"))
      self.lines = tuple(tuple(str(s) for s in line) for line in auto.get("lines", ()) if isinstance(line, list) and len(line) == 3)

  # *** what is where ***

  @property
  def rated(self):
    """The stars show. Ones given at a stop before stay in sight."""
    return bool(self.route) and (self.stars > 0 or (self.trip.distance_m >= RATE_DISTANCE_M and self.openpilot_s >= RATE_OPENPILOT_S))

  def heights(self):
    """(row, top of the lines, top of the stars, top of the notice, all)."""
    rows = len(trip_values(self.trip, self.price))
    rating, notice = RATING_H if self.rated else 0, NOTICE_H if self.trip.dpf_on else 0
    row = min(ROW_H, (MAX_H - HEAD_H - COLUMN_H - len(self.lines) * LINE_H - notice - rating) // rows)
    lines = HEAD_H + COLUMN_H + rows * row
    stars = lines + len(self.lines) * LINE_H
    return row, lines, stars, stars + rating, stars + rating + notice

  def press(self, x, y, in_park):
    """In the box's own pixels. The stars count in P only: this can be up for a frame after the gear has changed."""
    _, _, top, bottom, _ = self.heights()
    if self.rated and top <= y < bottom and in_park:
      star = math.floor((x - PAD - LABEL_W) / STAR_W) + 1
      if 1 <= star <= 5:
        self._rate(star)
      elif self.stars > 0 and W - PAD - CLEAR_W <= x < W - PAD:
        self._rate(0)
      return                      # beside a star: nothing, and the summary stays
    self.dismissed, self.shown = True, False

  def _rate(self, stars):
    self.save_failed = not equinox_drive_rating.save(self.route, stars, self.trip.distance_m / 1000., self.folder)
    if not self.save_failed:
      self.stars = stars

  def picture(self, sheet):
    values = trip_values(self.trip, self.price)
    row, lines_top, stars_top, notice_top, h = self.heights()
    key = values, self.week, self.month, self.lines, self.rated, self.stars, self.save_failed, self.trip.dpf_on

    def line(p, y):
      p.rect(PAD, y, W - 2 * PAD, 2, (255, 255, 255, 45))

    def text(p, x, y, string, largest, room, color, align="c"):
      size = fit(string, largest, room)
      p.text(x, middle(y, size), string, size, color, align)

    def paint(p):
      p.box(0, 0, W, h, 24, (0, 0, 0))
      p.clip_box(0, 0, W, h, 24)
      p.rect(0, 0, W, HEAD_H, (25, 75, 165))
      text(p, W / 2, HEAD_H / 2, "운행 요약", 42, W, WHITE)
      columns = [PAD + LABEL_W + TRIP_W / 2, PAD + LABEL_W + TRIP_W + PERIOD_W / 2, PAD + LABEL_W + TRIP_W + PERIOD_W * 1.5]
      for x, name in zip(columns, ("이번 운행", "이번 주", "이번 달"), strict=True):
        text(p, x, HEAD_H + COLUMN_H / 2, name, 32, PERIOD_W, GREY)
      size = min(40, row * 4 // 5)
      for i, value in enumerate(values):
        top = HEAD_H + COLUMN_H + i * row
        y = top + row / 2
        line(p, top)
        text(p, PAD, y, ROWS[i], min(34, size), LABEL_W - 6, GREY, "l")
        text(p, columns[0], y, value, size, TRIP_W - 8, VALUE_COLORS[i])
        for x, period in zip(columns[1:], (self.week, self.month), strict=True):
          text(p, x, y, period[i], min(36, size), PERIOD_W - 8, LIGHT)
      for i, (name, string, state) in enumerate(self.lines):
        y = lines_top + (i + .5) * LINE_H
        if i == 0:
          line(p, lines_top)
        text(p, PAD, y, name, 28, LABEL_W - 6, GREY, "l")
        text(p, PAD + LABEL_W, y, string, 28, W - LABEL_W - 2 * PAD, {"on": GREEN, "ended": AMBER}.get(state, LIGHT), "l")
      if self.rated:
        self._paint_rating(p, stars_top, text)
      if self.trip.dpf_on:
        p.box(PAD, notice_top + 4, W - 2 * PAD, NOTICE_H - 14, 12, GOLD)
        text(p, W / 2, notice_top + 4 + (NOTICE_H - 14) / 2, "DPF 재생 중 · 끝날 때까지 시동을 끄지 마세요", 32, W - 3 * PAD, (15, 15, 15))
      p.clip_off()
    return sheet.get("summary", key, Box(0, 0, W, h), paint)

  def _paint_rating(self, p, top, text):
    p.rect(0, top, W, RATING_H, (28, 32, 38))
    p.rect(0, top, W, 2, (255, 255, 255, 45))
    text(p, PAD, top + 34, "주행 평가", 36, LABEL_W - 6, WHITE, "l")
    note, color = ("저장하지 못했습니다", (255, 110, 90)) if self.save_failed else (f"{self.stars}점 저장됨", GREEN) if self.stars > 0 else \
                  ("별을 눌러 주세요", GREY)
    text(p, PAD, top + 78, note, 26, LABEL_W - 6, color, "l")
    for star in range(1, 6):
      x, y = PAD + LABEL_W + (star - .5) * STAR_W, top + RATING_H / 2 + 3
      points = [(x + r * math.sin(math.pi * i / 5), y - r * math.cos(math.pi * i / 5)) for i, r in enumerate((42., 42. * .42) * 5)]
      if star <= self.stars:
        p.polygon(points, GOLD)
      p.line(points, 4, GOLD if star <= self.stars else (150, 156, 163), closed=True)
    if self.stars > 0:
      x, y, h = W - PAD - CLEAR_W, top + 24, RATING_H - 44
      p.box(x, y, CLEAR_W, h, 12, None, (110, 116, 123), 2)
      text(p, x + CLEAR_W / 2, y + h / 2, "지우기", 28, CLEAR_W - 20, GREY)
