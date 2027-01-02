"""Equinox custom: the driving screen's pictures, from equinox-custom's equinox_hud.cc with its sizes, places and colours.

All numbers are pixels of a screen 1040 high (2141 wide on the comma 3, 1835 beside an open sidebar). Nothing here needs raylib:
equinox_hud.py puts the pictures up, and a PC can look at them without it.
"""
import functools
import math
import os
import time

from collections import namedtuple

import numpy as np

from openpilot.common.basedir import BASEDIR

from openpilot.frogpilot.selfdrive.ui.lib.equinox_canvas import Picture, arc, cubic, fit, load_image, middle, shorten, turned, width
from openpilot.frogpilot.selfdrive.ui.onroad.equinox_hud_state import BUMP, STAGE_COLORS, Icon, Pin, clamp, rounded
from openpilot.frogpilot.system.equinox_map_draw import font

HEIGHT = 1040
IMAGES = os.path.join(BASEDIR, "openpilot/frogpilot/selfdrive/assets/images")

WHITE, WHITE_TEXT, GREY = (255, 255, 255), (255, 255, 255, 245), (150, 150, 150)
GREEN, RED, AMBER, ORANGE = (120, 255, 120, 200), (255, 80, 40), (255, 200, 0), (255, 150, 30)
LEVELS = GREEN, AMBER, RED
CARD, PANEL, BAND = (0, 0, 0, 166), (0, 0, 0, 200), (25, 75, 165, 250)

# the three cards at the bottom left: speed, wheel, limit board (empty most of the time, so it is the last)
CARD_TOP, CARD_BOTTOM, CARD_R = 766, 1020, 27
SPEED_X, SPEED_W = 15, 197.5
BOARD_X, BOARD_W = 420.5, 179
WHEEL_X, WHEEL_D = 227, 152
NDA_TOP, NDA_H = 673, 83
GAP = 15
PIN_X, PIN_W = 615, 162

# tiles
TILE_X, TILE_Y, CELL_W, CELL_H, HEAD_H = 30, 379, 139, 136, 48
STRIP_Y, STRIP_H, STRIP_HEAD, STRIP_COLUMNS = 263, 104, 33, (100, 89, 89)
TIRE_X, TIRE_W = 320, 202
DPF_X, DPF_W = 534, 191
WIDE = 2000                       # narrower, a sidebar is open: it has TEMP, CPU and MEM, and there is no room for the gear
TIRE_LOW_PSI, TIRE_DANGER_PSI, DPF_HIGH_PCT, TANK_LITERS, STEER_MAX = 30, 26, 80, 52, 300

# right side
RIGHT_W, RIGHT_MARGIN, TURN_H, MAP_H, MAP_GAP = 634, 21, 205, 510, 12
MAP_W = 634 * 1040 / 1020         # painted in the comma 3's own pixels

# The alerts about turns, lane changes and this car's own notices stand in the middle, right under the blinker's label: the band at the bottom
# would cover the speed, the wheel and the turn box. All others keep the band.
LABEL_Y, LABEL_SIZE = 396, 80
ALERT_W, ALERT_PAD = 592, 18
ALERT_TURNS = {"equinoxAtcPromptLeft", "equinoxAtcPromptRight", "equinoxAtcSlowVoice", "equinoxAtcTurnSlowdown"}
ALERT_MOVES = {"laneChange", "preLaneChangeLeft", "preLaneChangeRight", "equinoxTurningLeft", "equinoxTurningRight"}
ALERT_NOTICES = {"equinoxHoldWheel", "equinoxSteerLimit", "equinoxNaviLink", "equinoxCameraBrake", "equinoxDpfStart", "equinoxDpfEnd", "equinoxDpfNear",
                 "equinoxBrakePlacesOn", "equinoxBrakePlacesOff", "equinoxCameraMemoryOn", "equinoxCameraMemoryOff",
                 "equinoxTurnMemoryOn", "equinoxTurnMemoryOff"}
ALERT_BLOCKED = {"laneChangeBlocked"}
USER_PROMPT = 1                   # log.SelfdriveState.AlertStatus.userPrompt
# ground, first line, second line, shadow
ALERT_AMBER = (255, 196, 0, 245), (15, 15, 15), (40, 40, 40), None
ALERT_GREEN = (0, 175, 85, 245), WHITE, (255, 255, 255, 230), (0, 0, 0, 160)
ALERT_RED = (210, 30, 30, 245), WHITE, (255, 255, 255, 230), (0, 0, 0, 160)

LEAD_COLORS = (255, 214, 10), (255, 150, 0), (255, 45, 45)
MARKED_S = 1.5

Box = namedtuple("Box", "x y w h")
Sprite = namedtuple("Sprite", "pixels left top")


class Layout:
  def __init__(self, w):
    self.w = w
    self.wide = w >= WIDE
    self.columns = 5 if self.wide else 4
    left, tail = PIN_X + PIN_W, w - RIGHT_MARGIN
    map_left = tail - MAP_W
    # The turn box stands in the middle with the map right of it, or beside an open sidebar at the right below the map
    self.centred = map_left - left - 2 * GAP >= RIGHT_W
    if self.centred:
      self.turn = Box(round((left + map_left - RIGHT_W) / 2), CARD_BOTTOM - TURN_H, RIGHT_W, TURN_H)
    else:
      self.turn = Box(tail - RIGHT_W, 818, RIGHT_W, TURN_H)
    self.map_right, self.map_bottom = tail, CARD_BOTTOM if self.centred else self.turn.y - MAP_GAP
    self.road = left + GAP, map_left - GAP

  def cell(self, column, row):
    return Box(TILE_X + column * CELL_W, TILE_Y + row * CELL_H, CELL_W, CELL_H)

  def tiles(self):
    """The ones a tap does something on."""
    found = {"personality": self.cell(0, 1), "pedal": self.cell(1, 1), "launch": self.cell(self.columns - 2, 1)}
    if self.wide:
      found["mark"] = self.cell(2, 1)
    return found


class Sheet:
  """The pictures, painted again only when what they show has changed. Painting stops for this frame once it has taken BUDGET_S: the rest shows
  what it showed before (or nothing yet). What has waited longest is painted in any case, so nothing waits forever."""
  BUDGET_S = .015

  def __init__(self, scale, budget=None):
    self.scale = scale
    self.budget = self.BUDGET_S if budget is None else budget
    self.kept, self.grounds = {}, {}
    self.painted, self.used, self.number = 0, 0., 0
    self.waiting, self.late, self.oldest = {}, {}, None          # {name: the frame since which it waits}

  def drop(self, name):
    """It is no longer up: when it comes back late, its old picture is not shown in the meantime."""
    self.kept.pop(name, None)
    self.late.pop(name, None)

  def frame(self):
    """A new frame begins."""
    self.waiting, self.late, self.used, self.number = self.late, {}, 0., self.number + 1
    self.oldest = min(self.waiting, key=self.waiting.get, default=None)

  def get(self, name, key, box, paint, ground=None):
    """ground: (key, paint), what stays below while only the top changes."""
    kept = self.kept.get(name)
    if kept is not None and kept[0] == (key, box):
      return kept[1]
    if name != self.oldest and self.used >= self.budget:
      self.late[name] = self.waiting.get(name, self.number)
      return kept[1] if kept is not None else None
    start = time.perf_counter()
    picture = Picture(*box, self.scale)
    if ground is not None:
      below = self.grounds.get(name)
      if below is None or below[0] != (ground[0], box):
        ground[1](picture)
        below = self.grounds[name] = (ground[0], box), picture.px.copy()
      picture.clip = None
      picture.px[...] = below[1]
    paint(picture)
    kept = self.kept[name] = (key, box), Sprite(picture.pixels(), picture.left, picture.top)
    self.painted += 1
    self.used += time.perf_counter() - start
    return kept[1]


@functools.cache
def image(name):
  return load_image(os.path.join(IMAGES, f"equinox_{name}.png"))


def distance(m):
  return f"{m}m" if m < 1000 else f"{m / 1000.:.1f}km"


# *** header ***

def clock(sheet, wall):
  text = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(wall + 9 * 3600))           # Korea, as a log is looked up
  return sheet.get("clock", text, Box(20, 20, 470, 50), lambda p: p.text(20, 55, text, 40, (255, 255, 255, 220)))


def info_line(sheet, d, layout):
  text = f"(LatA:{d.lat_accel_factor:.3f},Fri:{d.friction:.3f}) SR({d.steer_ratio:.2f})"
  size = fit(text, 40, layout.w - 520, 24)
  return sheet.get("info", text, Box(500, 20, 700, 50), lambda p: p.text(500, 55, text, size, (0, 255, 0)))


# *** the cards at the bottom left ***

def speed_color(accel):
  """Bluer as it speeds up, redder as it slows down. In steps, so that it is not painted anew for every breath of the car."""
  a = clamp(255 - (90 * accel if accel > 0 else -85 * accel), 80 if accel > 0 else 60, 255)
  a = min(int(a / 8. + .5) * 8, 255)
  return (a, a, 255, 230) if accel > 0 else (255, a, a, 230)


def speed_panel(sheet, d):
  cruise = (str(int(d.cruise_kph + .5)), GREEN) if d.cruise_set else ("N/A", (255, 255, 255, 180))
  target = str(int(d.apply_kph + .5)) if d.cruise_set and d.apply_kph > 0. else "MAX"
  rows = cruise, (str(int(d.v_ego_kph + .5)), speed_color(d.a_ego)), (target, (255, 127, 0, 200))

  h, third = CARD_BOTTOM - CARD_TOP, (CARD_BOTTOM - CARD_TOP) / 3

  def ground(p):
    p.box(SPEED_X, CARD_TOP, SPEED_W, h, CARD_R, CARD)
    p.rect(SPEED_X, CARD_TOP + third, SPEED_W, third, (75, 78, 84))

  def paint(p):
    for (text, color), largest, y in zip(rows, (81, 89, 81), (CARD_TOP + third / 2 - 5, CARD_TOP + h / 2, CARD_BOTTOM - third / 2 + 5), strict=True):
      size = fit(text, largest, SPEED_W - 24, 20)
      p.text(SPEED_X + SPEED_W / 2, middle(y, size), text, size, color, "c")
  return sheet.get("speed", rows, Box(SPEED_X, CARD_TOP, SPEED_W, h), paint, (None, ground))


def board_shows(d):
  """(what, speed, metres): bump, parking or a speed limit ahead; None without any."""
  if d.bump_dist > 0:
    return "bump", 0, d.bump_dist
  if d.nda_active > 0 and d.cam_type == 17 and d.cam_dist > 0:
    return "parking", 0, d.cam_dist
  if d.cam_type != BUMP and d.cam_limit > 0 and d.cam_dist > 0:
    return "limit", d.cam_limit, d.cam_dist
  if d.sec_limit > 0 and d.sec_dist > 0:
    return "limit", d.sec_limit, d.sec_dist
  return None


def limit_board(sheet, d):
  shows = board_shows(d)
  if shows is None:
    return None
  what, limit, metres = shows

  cx, cy = BOARD_X + BOARD_W / 2, CARD_TOP + BOARD_W / 2

  def ground(p):
    p.box(BOARD_X, CARD_TOP, BOARD_W, CARD_BOTTOM - CARD_TOP, CARD_R, CARD)
    if what == "bump":
      bump_sign(p, cx, cy, 155)
    elif what == "parking":
      parking_sign(p, cx, cy, 155)
    else:
      p.disc(cx, cy, 77.5, WHITE)
      p.disc(cx, cy, 62.5, None, (255, 0, 0), 21)
      size = 60 if limit < 100 else 49
      p.text(cx, middle(cy, size), str(limit), size, (0, 0, 0), "c")

  def paint(p):
    p.text(cx, middle((CARD_TOP + BOARD_W + CARD_BOTTOM) / 2, 47), distance(metres), 47, (255, 255, 255, 230), "c")
  return sheet.get("board", shows, Box(BOARD_X, CARD_TOP, BOARD_W, CARD_BOTTOM - CARD_TOP), paint, (shows[:2], ground))


def bump_sign(p, cx, cy, size):
  k = size / 1920
  def at(points):
    return [(cx + (x - 960) * k, cy + (y - 847) * k) for x, y in points]
  outline = at(((960, 147), (120, 1600), (1800, 1600)))
  for color, line in ((WHITE, 230), ((0xD3, 0x1F, 0x25), 180)):
    p.polygon(outline, color)
    p.line(outline, line * k, color, closed=True)
  p.polygon(at(((960, 259), (240, 1505), (1680, 1505))), (0xF8, 0xA7, 0x0F))
  hump = np.concatenate((cubic((590, 1321), (700, 1175), (830, 1135), (960, 1135)), cubic((960, 1135), (1090, 1135), (1220, 1175), (1329, 1321))))
  p.polygon(at([(452, 1321), *hump, (1468, 1321), (1468, 1413), (452, 1413)]), (0, 0, 0))


def parking_sign(p, cx, cy, size):
  k = size / 512
  def at(points):
    return [(cx + (x - 256) * k, cy + (y - 256) * k) for x, y in points]
  face, red = (0xF8, 0xF8, 0xF8), (0xFF, 0x2D, 0x2D)
  p.disc(cx, cy, 226 * k, face)
  p.bar(*at(((112, 124), (388, 400))), 36 * k, red)
  letter = [np.array(c, np.float64) for c in font().outline(font().chars[ord("P")]) if len(c) > 2]
  low, high = np.min([c.min(0) for c in letter], 0), np.max([c.max(0) for c in letter], 0)
  letter = [at(np.stack((190 + (c[:, 0] - low[0]) / (high[0] - low[0]) * 175, 140 + (high[1] - c[:, 1]) / (high[1] - low[1]) * 225), 1)) for c in letter]
  for contour in letter:
    p.line(contour, 56 * k, face, closed=True)
  p.polygons(letter, (0x1E, 0x1E, 0x1E))
  p.disc(cx, cy, 190 * k, None, red, 36 * k)


@functools.lru_cache(maxsize=360)
def wheel_at(degrees):
  return turned(image("wheel"), degrees)


def wheel_card(sheet, d):
  """The wheel turns with the real one: green hands off, black hands on, orange at the largest torque."""
  angle = rounded(d.steering_angle)
  ground = (255, 140, 0, 230) if rounded(d.steer_out * STEER_MAX) >= STEER_MAX else (0, 0, 0, 220) if d.steering_pressed else (23, 134, 68, 220)

  cx, cy = WHEEL_X + BOARD_W / 2, CARD_TOP + BOARD_W / 2

  def below(p):
    p.box(WHEEL_X, CARD_TOP, BOARD_W, CARD_BOTTOM - CARD_TOP, CARD_R, CARD)
    p.disc(cx, cy, WHEEL_D / 2, ground)

  def paint(p):
    picture = wheel_at(-angle % 360)
    half = len(picture) / 2 / p.scale
    p.image(cx - half, cy - half, picture)
    p.text(cx, middle((cy + WHEEL_D / 2 + CARD_BOTTOM) / 2, 43), f"{angle}°", 43, (0, 255, 0), "c")
  return sheet.get("wheel", (angle, ground), Box(WHEEL_X, CARD_TOP, BOARD_W, CARD_BOTTOM - CARD_TOP), paint, (ground, below))


EVENTS = {1: "단속카메라", 2: "구간단속", 3: "구간단속", 4: "구간단속", 6: "신호단속", 7: "이동식카메라", 8: "단속카메라", 9: "버스전용", 11: "갓길감시",
          12: "끼어들기", 13: "교통정보수집", 15: "과적단속", 16: "적재불량", 17: "주차단속", 19: "철길건널목", 20: "스쿨존", 22: "방지턱", 25: "휴게소",
          26: "톨게이트", 27: "안개주의", 29: "사고다발", 30: "급커브", 32: "급경사", 33: "야생동물", 90: "사고발생", 91: "공사중", 92: "재난발생"}


def nda_badge(sheet, d):
  """The phone is linked: what is ahead and how far, or the kind of road."""
  if not (d.nda_fresh and d.nda_active > 0):
    return None
  color = (255, 200, 0)
  if d.bump_dist > 0:
    text = f"{EVENTS[BUMP]} {distance(d.bump_dist)}"
  elif d.cam_dist > 0 and d.cam_type != BUMP and (d.cam_type != 0 or d.cam_limit > 0):
    text = f"{EVENTS.get(d.cam_type or 1, '안전정보')} {distance(d.cam_dist)}"
  elif d.sec_limit > 0 and d.sec_dist > 0:
    text = f"구간단속 {distance(d.sec_dist)}"
  else:
    text, color = "고속도로" if d.is_highway else "일반도로", (0, 255, 0)
  w = round(max(width(text, 43) + 38, 145))

  return sheet.get("nda", text, Box(SPEED_X, NDA_TOP, w, NDA_H),
                   lambda p: p.text(SPEED_X + w / 2, middle(NDA_TOP + NDA_H / 2, 43), text, 43, color, "c"),
                   (None, lambda p: p.box(SPEED_X, NDA_TOP, w, NDA_H, 10, (0, 0, 0, 160))))


# *** tiles ***

def tile_panel(sheet, layout):
  w = layout.columns * CELL_W

  def paint(p):
    p.box(TILE_X, TILE_Y, w, 2 * CELL_H, 12, PANEL)
    p.clip_box(TILE_X, TILE_Y, w, 2 * CELL_H, 12)
    for row in range(2):
      p.rect(TILE_X, TILE_Y + row * CELL_H, w, HEAD_H, BAND)
    for row in range(2):
      for column in range(1, layout.columns):
        p.rect(TILE_X + column * CELL_W - 1, TILE_Y + row * CELL_H + 6, 2, CELL_H - 12, (255, 255, 255, 45))
  return sheet.get("panel", None, Box(TILE_X, TILE_Y, w, 2 * CELL_H), paint)


def title(p, cell, text):
  size = fit(text, 33, CELL_W - 6)
  p.text(cell.x + CELL_W / 2, middle(cell.y + HEAD_H / 2, size), text, size, WHITE, "c")


def value(p, cell, text, color, widest, bar=None):
  top, bottom = cell.y + HEAD_H + 8, cell.y + CELL_H - 8 - (19 if bar is not None else 0)
  size = min(fit(widest, 140, CELL_W - 16), int((bottom - top) / .735))
  p.text(cell.x + CELL_W / 2, middle((top + bottom) / 2, size), text, size, color, "c")
  if bar is not None:
    x, y, w = cell.x + 16, cell.y + CELL_H - 20, CELL_W - 32
    p.box(x, y, w, 8, 4, (118, 126, 139, 200))
    if bar > 0.:
      p.box(x, y, max(w * min(bar, 1.), 8), 8, 4, (255, 0, 0))


def tiles(sheet, d, icon, marks, marked, layout):
  """marks: this drive's bookmarks; marked: one was just made."""
  def tile(name, column, row, key, paint):
    cell = layout.cell(column, row)
    return sheet.get(name, key, cell, lambda p: paint(p, cell))

  def plain(name, column, row, text, shown, color, widest, bar=None):
    def paint(p, cell):
      title(p, cell, text)
      value(p, cell, shown, color, widest, bar)
    return tile(name, column, row, (text, shown, color, bar), paint)

  def switch(name, column, row, text, on):
    return plain(name, column, row, text, "ON" if on else "OFF", GREEN if on else RED, "OFF")

  last = layout.columns - 1
  pedal = rounded(clamp(d.pedal_out, 0., .85) * 100)
  steer = rounded(d.steer_out * STEER_MAX)
  found = [tile_panel(sheet, layout), plain("pedal_out", 0, 0, "페달 신호", str(pedal), WHITE_TEXT, "100", pedal / 85), pedal_tile(sheet, d, icon, layout)]

  def steer_tile(p, cell):
    if steer >= STEER_MAX:
      p.rect(cell.x + 1, cell.y + HEAD_H, CELL_W - 2, CELL_H - HEAD_H, (255, 140, 0, 230))
    title(p, cell, "조향 신호")
    value(p, cell, str(steer), WHITE_TEXT, "300", steer / STEER_MAX)
  found.append(tile("steer", last - 1, 0, steer, steer_tile))
  found.append(switch("acc", last, 0, "ACC", d.long_active))
  found.append(plain("follow", 0, 1, "Relaxed" if d.relaxed else "Standard", f"{d.t_follow:.2f}", GREEN, "8.88"))
  found.append(plain("level", 1, 1, "페달 AUTO" if d.pedal_auto else "페달 강도", ("LOW", "MID", "HIGH")[d.pedal_level],
                     (GREEN, (255, 185, 15, 220), RED)[d.pedal_level], "HIGH"))
  found.append(switch("launch", last - 1, 1, "자동 출발", d.launch_boost))
  found.append(switch("lkas", last, 1, "LKAS", d.lat_active))
  if layout.wide:
    text, color = gear_text(d)
    found.append(plain("gear", 2, 0, "기어", text, color, "8→8"))
    rpm = (f"{max(d.engine_rpm // 10 * 10, 0):,}", LEVELS[2 if d.engine_rpm >= 4500 else 1 if d.engine_rpm >= 3000 else 0]) if d.car_seen else ("--", GREY)

    def rpm_tile(p, cell):
      if marked:
        mark_shown(p, cell)
      else:
        mark_title(p, cell, marks)
        value(p, cell, *rpm, "8,888")
    found.append(tile("rpm", 2, 1, marked or (rpm, marks), rpm_tile))
  return found


def gear_text(d):
  if not d.car_seen or d.gear_shifter == "unknown":
    return "--", GREY
  if d.gear_shifter in ("park", "neutral"):
    return d.gear_shifter[0].upper(), (245, 245, 245)
  if d.gear_shifter == "reverse":
    return "R", ORANGE
  if not 1 <= d.gear <= 10:
    return "D", GREEN
  if 1 <= d.gear_target <= 10 and d.gear_target != d.gear:
    return f"{d.gear}→{d.gear_target}", AMBER
  return f"D-{d.gear}", GREEN


def mark_title(p, cell, marks):
  """A tap on the RPM tile marks the moment: a flag beside the name, and how many this drive has."""
  amber, number = (255, 176, 0), str(min(marks, 99)) if marks else ""
  count, gap = (25, 4) if marks > 9 else (29, 7)
  x = cell.x + (CELL_W - width("RPM", 33) - gap - 21 - (gap - 2 + width(number, count) if number else 0)) / 2
  base = middle(cell.y + HEAD_H / 2, 33)
  p.text(x, base, "RPM", 33, WHITE)
  x, top = x + width("RPM", 33) + gap, cell.y + (HEAD_H - 27) / 2
  p.rect(x, top, 4, 27, amber)
  p.polygon(((x + 4, top), (x + 21, top + 8), (x + 4, top + 16)), amber)
  p.text(x + 21 + gap - 2, base, number, count, amber)


def mark_shown(p, cell):
  """Seen from the corner of the eye."""
  cx, cy = cell.x + CELL_W / 2, cell.y + 44
  p.rect(cell.x + 1, cell.y, CELL_W - 2, CELL_H, (0, 165, 80))
  p.line(((cx - 26, cy), (cx - 7, cy + 19), (cx + 26, cy - 19)), 11, WHITE)
  p.text(cx, middle(cell.y + 102, 40), "기록됨", 40, WHITE, "c")


def pedal_tile(sheet, d, icon, layout):
  cell = layout.cell(1, 0)
  if d.gear_shifter == "park":              # the pedals do nothing: litres left and, in brackets, missing to a full tank
    left = clamp(rounded(d.fuel_level_pct / 100. * TANK_LITERS), 0, TANK_LITERS)
    text = f"{left}({TANK_LITERS - left})L" if d.fuel_level_pct > 0. else "--"

    def fuel(p):
      title(p, cell, "연료 잔량")
      value(p, cell, text, GREY if text == "--" else WHITE_TEXT, "88(88)L")
    return sheet.get("state", text, cell, fuel)

  idle, violet = (200, 200, 200, 200), (60, 210, 240)
  color = {Icon.ACCEL: GREEN, Icon.BRAKE: (255, 185, 15), Icon.PLACE_SAVED: (255, 185, 15), Icon.PLACE_AHEAD: (200, 200, 200), Icon.BOOST: (225, 255, 239),
           Icon.PLACE_EASING: violet, Icon.ENGINE_BRAKE: violet, Icon.HOLD: (61, 220, 107) if d.engaged else idle,
           Icon.DECEL: RED if d.engaged else idle, Icon.FUEL_CUT: GREEN}[icon]

  def paint(p):
    title(p, cell, "페달 상태")
    cx, cy = cell.x + CELL_W / 2, cell.y + HEAD_H + (CELL_H - HEAD_H) / 2
    if icon == Icon.FUEL_CUT:
      fuel_cut(p, cx, cy, d.fuel_cut_pct)
    elif icon in (Icon.PLACE_SAVED, Icon.PLACE_AHEAD, Icon.PLACE_EASING):
      place_pin(p, cx, cy, 80, icon, color)
    else:
      pedal_icon(p, cx, cy, icon, color)
  return sheet.get("state", (icon, color, d.fuel_cut_pct if icon == Icon.FUEL_CUT else 0), cell, paint)


ARROW = (4, 12), (5.41, 13.41), (11, 7.83), (11, 20), (13, 20), (13, 7.83), (18.58, 13.42), (20, 12), (12, 4)
CHEVRON = (6, 17.59), (7.41, 19), (12, 14.42), (16.59, 19), (18, 17.59), (12, 11.59)


def pedal_icon(p, cx, cy, icon, color):
  size = {Icon.BOOST: 72 * 24 / 14, Icon.HOLD: 96, Icon.BRAKE: 80, Icon.ENGINE_BRAKE: 72 * 24 / 20}.get(icon, 72 * 24 / 16)

  def at(points):
    return [(cx + (x - 12) * size / 24, cy + (y - 12) * size / 24) for x, y in points]
  if icon == Icon.ACCEL:
    p.polygon(at(ARROW), color)
  elif icon == Icon.DECEL:
    p.polygon(at([(x, 24 - y) for x, y in ARROW]), color)
  elif icon == Icon.BOOST:
    p.polygon(at(CHEVRON), color)
    p.polygon(at([(x, y - 6.59) for x, y in CHEVRON]), color)
  elif icon == Icon.ENGINE_BRAKE:           # the foot eases off: a pedal with three treads and an arrow up
    line = size * 1.4 / 24
    p.line(at(((3, 22), (6.5, 7.5), (13, 7.5), (12, 22))), line, color, closed=True)
    for y in (11.4, 14.9, 18.4):
      k = (y - 7.5) / 14.5
      p.bar(*at(((6.5 - 3.5 * k, y), (13 - k, y))), line * .75, color)
    p.polygon(at(((18, 2), (21.5, 6.8), (19.2, 6.8), (19.2, 11.5), (16.8, 11.5), (16.8, 6.8), (14.5, 6.8))), color)
  elif icon == Icon.HOLD:                   # (A)
    r, pen = size * .33, size * .1
    p.disc(cx, cy, r, None, color, pen)
    p.line(arc(cx, cy, size * .5, 135, 225), pen, color)
    p.line(arc(cx, cy, size * .5, -45, 45), pen, color)
    h, w = r * .58, r * .46
    p.line(((cx - w, cy + h), (cx, cy - h), (cx + w, cy + h)), pen * .9, color)
    p.line(((cx - w * .52, cy + h * .22), (cx + w * .52, cy + h * .22)), pen * .9, color)
  else:                                     # a brake disc with its caliper
    half, black = size / 2, (0, 0, 0)

    def sector(inner, outer, start, stop, fill):
      p.polygon(np.concatenate((arc(cx, cy, outer * half, start, stop), arc(cx, cy, inner * half, stop, start))), fill)
    p.disc(cx, cy, .86 * half, color)
    p.disc(cx, cy, .3 * half, black)
    for i in range(5):
      a = math.radians(90 + 72 * i)
      p.disc(cx + .58 * half * math.cos(a), cy + .58 * half * math.sin(a), .11 * half, black)
    sector(.5, 1., -80, -10, black)
    sector(.58, .94, -74, -16, (255, 90, 40))


def place_pin(p, cx, cy, size, icon, color):
  """A remembered braking place: solid with a plus just saved, an outline ahead, solid with an arrow down while it eases the pedal."""
  def at(points):
    return [(cx + (x - 12) * size / 24, cy + (y - 12) * size / 24) for x, y in points]

  def pin(r, y, shoulder, tip):
    return at([*arc(12, y, r, 180, 360), *cubic((12 + r, y), (12 + r, shoulder), (12, tip), (12, tip)),
               *cubic((12, tip), (12, tip), (12 - r, shoulder), (12 - r, y))])
  if icon == Icon.PLACE_AHEAD:
    p.line(pin(6.8, 9.3, 14.3, 21.3), size * 2.2 / 24, color, closed=True)
    p.disc(*at([(12, 9.3)])[0], size * 2 / 24, color)
    return
  black, line = (0, 0, 0), size * 2.1 / 24
  p.polygon(pin(8.5, 9.5, 15.5, 23.3), color)
  p.bar(*at(((12, 5.7), (12, 13.3))), line, black)
  if icon == Icon.PLACE_SAVED:
    p.bar(*at(((8.2, 9.5), (15.8, 9.5))), line, black)
  else:
    p.line(at(((8.6, 10.1), (12, 13.5), (15.4, 10.1))), line, black)


def fuel_cut(p, cx, cy, pct):
  """A leaf, and the share of the drive without fuel."""
  def at(points):
    return [(cx - 38 + x * .62, cy + y * .62) for x, y in points]
  green = (97, 208, 103)
  p.polygon(at([*cubic((-26, 28), (-46, -14), (-14, -36), (34, -34)), *cubic((34, -34), (40, 16), (8, 44), (-26, 28))]), green)
  p.line(at(cubic((-29, 28), (-18, 12), (-3, 1), (17, -16))), 3.4, (0, 0, 0))
  p.line(at(((-36, 38), (-28, 27))), 3.4, green)
  number = str(pct)
  x, base = cx + 25 - (width(number, 41) + 2 + width("%", 25)) / 2, cy + .36 * 41
  p.text(x, base, number, 41, WHITE_TEXT)
  p.text(x + width(number, 41) + 2, base, "%", 25, WHITE_TEXT)


# *** above the tiles ***

def device_strip(sheet, d):
  columns = ("TEMP", f"{d.temp_c}°C", LEVELS[d.temp_level]), ("CPU", f"{d.cpu_pct}%", LEVELS[d.cpu_level]), ("MEM", f"{d.memory_pct}%", LEVELS[d.memory_level])
  box = Box(TILE_X, STRIP_Y, sum(STRIP_COLUMNS), STRIP_H)

  def paint(p):
    p.box(*box, 12, PANEL)
    p.clip_box(*box, 12)
    p.rect(box.x, box.y, box.w, STRIP_HEAD, BAND)
    p.clip_off()
    largest, x = min(fit("88°C", 41, 94), fit("88%", 41, 83)), box.x
    for i, ((name, text, color), w) in enumerate(zip(columns, STRIP_COLUMNS, strict=True)):
      if i:
        p.rect(x - 1, box.y + STRIP_HEAD + 8, 2, STRIP_H - STRIP_HEAD - 16, (255, 255, 255, 50))
      p.text(x + w / 2, middle(box.y + STRIP_HEAD / 2, 21), name, 21, WHITE, "c")
      size = fit(text, largest, w - 6)
      p.text(x + w / 2, middle(box.y + (STRIP_HEAD + STRIP_H) / 2, size), text, size, color, "c")
      x += w
  return sheet.get("device", columns, box, paint)


def tire_box(sheet, d):
  """The car from above with each wheel's pressure beside it, psi. Orange, then red, when low."""
  box = Box(TIRE_X, STRIP_Y, TIRE_W, STRIP_H)

  def paint(p):
    cx, cy = box.x + box.w / 2, box.y + box.h / 2
    p.box(*box, 12, PANEL)
    p.box(cx - 26, box.y, 52, box.h, 18, (201, 206, 211))
    for y, h in ((cy - 28, 19), (cy + 23, 12)):       # windscreen and rear window
      p.box(cx - 19, y, 38, h, 5, (44, 58, 70))
    out = 26 + 4 + 6.5
    size = fit("88", 48, box.w / 2 - out - 8)
    for i, psi in enumerate(d.tire_psi):
      side, end = -1 if i % 2 == 0 else 1, -1 if i < 2 else 1
      wheel, text = GREEN, WHITE_TEXT
      if psi < TIRE_LOW_PSI:
        wheel = text = GREY if psi <= 0 else RED if psi < TIRE_DANGER_PSI else ORANGE
      p.box(cx + side * 30 - 6.5, cy + end * 29 - 14.5, 13, 29, 4, wheel)
      p.text(cx + side * (box.w / 2 + out) / 2, middle(cy + end * box.h * .22, size), str(psi) if psi > 0 else "--", size, text, "c")
  return sheet.get("tires", d.tire_psi, box, paint)


def dpf_left(minutes):
  return "DPF 재생 중" if minutes < 0 else f"약 {minutes}분 남음" if minutes > 0 else "곧 끝남"


def dpf_box(sheet, d):
  """The exhaust filter's can, its honeycomb filled up to the soot. Regenerating, the whole can glows."""
  key = d.dpf_regen, d.dpf_minutes_left if d.dpf_regen else d.dpf_soot
  box = Box(DPF_X, STRIP_Y, DPF_W, STRIP_H)

  def paint(p):
    regen, soot = d.dpf_regen, d.dpf_soot

    def at(points):
      return [(box.x + x, box.y + y) for x, y in points]
    p.box(*box, 12, PANEL)
    p.clip_box(*box, 12)
    can = at(((0, 28), (18, 28), (38, 5), (149, 5), (169, 28), (191, 28), (191, 46), (169, 46), (149, 69), (38, 69), (18, 46), (0, 46)))
    if regen:
      for i in range(1, 7):
        p.line(can, 5 * i, (255, 110, 20, 34), closed=True)
    p.polygon(can, ((255, 196, 80), (232, 84, 24)) if regen else ((196, 202, 208), (96, 102, 110)))
    p.box(box.x + 44, box.y + 10, 99, 54, 6, (74, 22, 6) if regen else (24, 28, 32))

    def cells(top, kinds):
      """kinds: (colour, which)."""
      p.clip_box(box.x + 47, box.y + top, 93, 64 - top)
      for color, which in kinds:
        p.polygons([at(arc(50.5 + k * 10.9 + (5.45 if row % 2 else 0.), 9.5 + row * 9.45, 5.5, 30, 390)[::10]) for row in range(7) for k in range(-1, 9)
                    if which(row + k)], color)
    if regen:
      cells(10, (((255, 190, 70), lambda n: n % 3 != 0), ((255, 232, 140), lambda n: n % 3 == 0)))
    else:
      cells(10, (((66, 73, 80), lambda n: True),))
      if soot > 0:
        cells(64 - 54 * min(soot, 100) / 100, ((AMBER if soot >= DPF_HIGH_PCT else (97, 208, 103), lambda n: True),))
    p.clip_off()
    if regen:
      p.text(box.x + box.w / 2, box.y + 95, dpf_left(d.dpf_minutes_left), 25, ORANGE, "c")
    else:
      p.text(box.x + 62, box.y + 95, "DPF", 25, (170, 176, 183), "c")
      p.text(box.x + 126, box.y + 95, f"{soot}%" if soot > 0 else "--", 29, GREY if soot <= 0 else AMBER if soot >= DPF_HIGH_PCT else GREEN, "c")
  return sheet.get("dpf", key, box, paint)


# *** blinker, corner memory, blind spot ***

def stage_label(sheet, blink, layout):
  if not blink.label:
    return None
  color, text = STAGE_COLORS[blink.stage], blink.label
  size = fit(text, LABEL_SIZE, layout.w - 1300 - 80, 40)
  w, h = round(width(text, size)) + 80, round(.9 * size) + 44
  box = Box(layout.w / 2 - w / 2 - 3, LABEL_Y - h / 2 - 3, w + 6, h + 6)

  def paint(p):
    p.box(box.x + 3, box.y + 3, w, h, 18, (0, 0, 0, 190), color, 5)
    p.text(layout.w / 2, middle(LABEL_Y, size), text, size, color, "c")
  return sheet.get("stage", (text, color), box, paint)


def alert_look(alert_type, status):
  """The colours of an alert that stands in the middle; None: it belongs in the band at the bottom."""
  name = alert_type.split("/")[0]
  if name in ALERT_BLOCKED:
    return ALERT_RED
  if name in ALERT_TURNS:
    return ALERT_AMBER
  if name in ALERT_MOVES or name in ALERT_NOTICES:
    return ALERT_AMBER if status == USER_PROMPT else ALERT_GREEN
  return None


def alert_box(sheet, text1, text2, look, layout):
  lines = [(text, fit(text, largest, ALERT_W - 40, 28), room, color)
           for text, largest, room, color in ((text1, 64, 26, look[1]), (text2, 38, 20, look[2])) if text]
  h = sum(size + room for _, size, room, _ in lines) + 2 * ALERT_PAD
  label_bottom = LABEL_Y + .45 * LABEL_SIZE + 22
  x, y = layout.w / 2 - ALERT_W / 2, max(HEIGHT / 2 - h / 2, label_bottom + 10)

  def paint(p):
    p.box(x, y, ALERT_W, h, 24, look[0], (0, 0, 0, 200), 3)
    top = y + ALERT_PAD
    for text, size, room, color in lines:
      base = middle(top + (size + room) / 2, size)
      if look[3] is not None:
        p.text(layout.w / 2 + 2, base + 2, text, size, look[3], "c")
      p.text(layout.w / 2, base, text, size, color, "c")
      top += size + room
  return sheet.get("alert", (text1, text2, look), Box(x - 3, y - 3, ALERT_W + 6, h + 6), paint)


def turn_pin(sheet, pin):
  """The corner ahead that the turn memory knows: a pin, and below it the metres to where the turn begins or what is going on."""
  if pin.state == Pin.NONE:
    return None
  edge, ground, arrow, body, text = {
    Pin.LOG: ((160, 166, 174), CARD, (69, 75, 82), (201, 206, 212), f"기록 {pin.dist}m"),
    Pin.BLINKER: ((255, 185, 15), (0, 0, 0, 175), (168, 104, 0), WHITE, "깜빡이"),
    Pin.NEAR: ((168, 110, 255), (58, 28, 120, 205), (90, 34, 196), WHITE, f"{pin.dist}m"),
    Pin.TURNING: ((0, 228, 48), (0, 100, 45, 205), (0, 128, 58), WHITE, "회전 중"),
  }[pin.state]
  y, left = CARD_BOTTOM - PIN_W, pin.side == 1

  def paint(p):
    p.box(PIN_X + 5, y + 5, PIN_W - 10, PIN_W - 10, 24, ground, edge, 10)
    cx, top, h = PIN_X + PIN_W / 2, y + 13, 84
    r = h * .385
    cy, tip = top + r, top + h
    p.polygon(np.concatenate((cubic((cx, tip), (cx - r * .35, top + h * .86), (cx - r, cy + r * .75), (cx - r, cy)), arc(cx, cy, r, 180, 360),
                              cubic((cx + r, cy), (cx + r, cy + r * .75), (cx + r * .35, top + h * .86), (cx, tip)))), body)
    k = r * 1.45 / 24

    def at(points):
      return [(cx + (x if left else -x) * k, cy + 1 + y * k) for x, y in points]
    p.line(at([(7, 11), (7, 1), *cubic((7, 1), (7, -2.3), (5.3, -4), (2, -4)), (-3, -4)]), 4.2 * k, arrow)
    p.polygon(at(((-10.5, -4), (-2, -11), (-2, 3))), arrow)
    size = fit(text, 41, PIN_W - 24)
    p.text(cx, middle(y + PIN_W * .78, size), text, size, WHITE, "c")
  return sheet.get("pin", (pin.state, left, text), Box(PIN_X, y, PIN_W, PIN_W), paint)


def blind_spots(sheet, d, layout):
  """A red glow from the side with a car beside, and the car."""
  found = []
  for left, shown in ((True, d.blindspot_left), (False, d.blindspot_right)):
    if not shown:
      continue
    box = Box(0 if left else layout.w - 150, 420, 150, HEIGHT - 420)

    def paint(p, box=box, left=left):
      fade = np.linspace(200., 0., p.w, dtype=np.float32)[None, :].repeat(p.h, 0) / 255.
      p._put(fade if left else fade[:, ::-1], 0, 0, (235, 30, 30))
      x, y = 26 if left else layout.w - 70, HEIGHT * 2 / 3 - 35
      p.box(x, y, 44, 70, 12, (255, 255, 255, 235))
      p.box(x + 7, y + 10, 30, 18, 5, (235, 30, 30, 235))
      p.box(x + 7, y + 48, 30, 12, 4, (235, 30, 30, 235))
    found.append(sheet.get("blind_left" if left else "blind_right", None, box, paint))
  return found


# *** the turn box and the road's name ***

def turn_shown(d):
  """While a route is guided."""
  return d.nda_fresh and d.go_pos_dist > 0 and d.go_pos_time > 0


TURN_WORDS = {1: "좌회전", 2: "우회전", 3: "왼쪽 분기", 4: "오른쪽 분기", 5: "회전교차로", 6: "톨게이트", 7: "유턴"}
TURN_ICONS = {1: "turn_left", 2: "turn_right", 3: "fork_slight_left", 4: "fork_slight_right", 5: "rotary", 6: "tollgate", 7: "turn_uturn"}


def two_lines(text, size, room):
  """Broken at a space or before a bracket in reach, else anywhere."""
  if width(text, size) <= room:
    return [text]
  reach = next((n for n in range(len(text), 1, -1) if width(text[:n], size) <= room), 1)
  cut = next((i for i in range(reach, reach // 2, -1) if i < len(text) and text[i] in " ("), reach)
  return [text[:cut].strip(), shorten(text[cut:].strip(), size, room)]


def turn_box(sheet, d, layout, wall):
  """Left the turn and the metres to it; beside it where it goes, the arrival, and the road or the camera ahead."""
  if not turn_shown(d):
    return None
  turn, metres = d.turn_info, int(d.dist_to_turn)
  far = "" if metres <= 0 else f"{metres} m" if metres < 1000 else f"{metres / 1000.:.1f} km"
  minutes = (d.go_pos_time + 59) // 60
  arrival = time.strftime("%H:%M", time.gmtime(wall + 9 * 3600 + d.go_pos_time))
  km = f"{d.go_pos_dist / 1000.:.1f}km" if d.go_pos_dist < 10000 else f"{d.go_pos_dist // 1000}km"
  way = d.tbt_text
  if way and turn != 8 and not way.endswith("방면"):
    way += " 방면"
  atc = "none" if not d.atc_type else "prepare" if "prepare" in d.atc_type else "canceled" if "canceled" in d.atc_type else \
        "none" if d.atc_type.startswith("none") else "on"
  box = layout.turn
  key = turn, minutes, arrival, km, way, atc, d.road_name, d.sdi_descr
  x0, y0, w, h = box
  whole = turn <= 0                          # nothing for the left column: the rows take its place, larger
  cx = x0 + 9 + 92

  def write(p, x, base, string, size, color, align="l"):
    p.text(x + 3, base + 3, string, size, (0, 0, 0, 200), align)
    p.text(x, base, string, size, color, align)

  def paint(p):
    if not whole:
      write(p, cx, y0 + h - 16, far, fit(far, 53, 172, 39), WHITE, "c")

  def ground(p):
    text = functools.partial(write, p)
    p.box(x0 + 1, y0 + 1, w - 2, h - 2, 34, (0, 0, 0, 205), WHITE, 2)
    yellow, blue = (255, 214, 10), (120, 215, 255)
    if not whole:
      if atc != "none":
        p.box(x0 + 9, y0 + 7, 184, h - 14, 17, {"on": (0, 228, 48), "prepare": (20, 110, 230), "canceled": (150, 150, 150, 170)}[atc])
      if turn in TURN_ICONS:
        icon = image(TURN_ICONS[turn])
        p.image(cx - icon.shape[1] / 2 / p.scale, y0 + 78 - icon.shape[0] / 2 / p.scale, icon)
      else:
        text(cx, y0 + 94, "목적지" if turn == 8 else f"감속:{turn}", 48, WHITE, "c")

    left = x0 + (26 if whole else 211)
    right = x0 + w - 21
    room = right - left
    base2, base3 = (y0 + 86, y0 + 158) if whole and not way else (y0 + 118, y0 + 181)
    size1, size2, size3 = (55, 50, 55) if whole else (51, 51, 49)

    # the road, or the camera's tag in its place; a long tag takes two rows
    lines = []
    if d.sdi_descr:
      size = fit(d.sdi_descr, 49, room - 12, 39)
      lines = [d.sdi_descr]
      if width(d.sdi_descr, size) > room - 12:
        size, lines = 49, two_lines(d.sdi_descr, 49, room - 12)
      first = base3 - (base3 - base2) * (len(lines) - 1)
      p.box(left - 11, first - 47, max(width(s, size) for s in lines) + 23, base3 - first + 59, 11, (0, 228, 48))
      for i, line in enumerate(lines):
        p.text(left, first + (base3 - base2) * i, line, size, (17, 17, 17))
    else:
      size = fit(d.road_name, size3, room, 39)
      text(left, base3, shorten(d.road_name, size, room), size, blue)

    # where the turn goes, and the turn; the turn on a row of its own when both do not fit
    word = TURN_WORDS.get(turn, "")
    both = way + ("  " if way and word else "") + word
    if len(lines) < 2 and way and word and width(both, 39) > room:
      size = fit(way, 51, room, 33)
      text(left, y0 + 60, shorten(way, size, room), size, yellow)
      text(left, base2, word, fit(word, 51, room, 39), yellow)
      return
    size = fit(both, size1, room, 39)
    if word and way:
      way_shown = shorten(way, size, room - width("  " + word, size))
      text(left, y0 + 60, f"{way_shown}  {word}", size, yellow)
    else:
      text(left, y0 + 60, shorten(both, size, room), size, yellow)
    if len(lines) < 2:
      first = f"도착: {minutes}분({arrival})"
      size = next((n for n in range(size2, 33, -1) if width(first, n) + 16 + width(km, n) <= room), 33)
      text(left, base2, shorten(first, size, room - 16 - width(km, size)), size, WHITE)
      text(right, base2, km, size, WHITE, "r")
  return sheet.get("turn", (far, key), box, paint, (key, ground))


def road_strip(sheet, d, layout):
  """The road's name in the middle below. While a route is guided the turn box has it."""
  left, right = layout.road
  room = right - left - 44
  if not d.road_name or turn_shown(d) or room < 200:
    return None
  name = shorten(d.road_name, 44, room)
  w = round(width(name, 44)) + 44
  box = Box(round((left + right - w) / 2), CARD_BOTTOM - 72, w, 72)

  def paint(p):
    p.box(*box, CARD_R, (24, 72, 120, 204))
    p.text(box.x + w / 2, middle(box.y + 36, 44), name, 44, WHITE, "c")
  return sheet.get("road", name, box, paint)


# *** the car ahead ***

def lead_pill(sheet, text, danger):
  """Painted at 0, 0: it goes where the car ahead is."""
  w, h = math.ceil(width(text, 40) / 12.) * 12 + 47, 71             # in steps: it does not breathe with every digit
  return sheet.get("lead", (text, danger), Box(0, 0, w + 4, h + 4),
                   lambda p: p.text(2 + w / 2, middle(2 + h / 2, 40), text, 40, WHITE, "c"),
                   (danger, lambda p: p.box(2, 2, w, h, h / 2, (17, 17, 17, 235), LEAD_COLORS[danger], 4)))


def lead_top(marker_top, marker_bottom, h, bottom, above):
  """Below the car's mark, or above it where that would run into what stands at the bottom. Back below only with some room, so that it does not
  jump. Returns (top, above)."""
  limit = bottom - 72 - 10
  above = marker_bottom + 10 + h > limit - (30 if above else 0)
  return (min(marker_top - 10, limit) - h if above else marker_bottom + 10), above


def pictures(sheet, state, layout, now, wall, parked):
  """All of them from the lowest to the topmost, but for the car ahead. parked: the summary of the drive is up."""
  d = state.data
  found = [clock(sheet, wall), info_line(sheet, d, layout)]
  if d.started:
    found += [speed_panel(sheet, d), limit_board(sheet, d), wheel_card(sheet, d), nda_badge(sheet, d)]
    found += tiles(sheet, d, state.pedal.icon(d), state.marks, now - state.mark_t < MARKED_S, layout)
    if layout.wide:
      found += [device_strip(sheet, d) if d.device_seen else None, tire_box(sheet, d), dpf_box(sheet, d)]
    if not parked:
      found += [turn_pin(sheet, state.pin), turn_box(sheet, d, layout, wall), road_strip(sheet, d, layout)]
    found += [stage_label(sheet, state.blink, layout), *blind_spots(sheet, d, layout)]
  return [sprite for sprite in found if sprite is not None]
