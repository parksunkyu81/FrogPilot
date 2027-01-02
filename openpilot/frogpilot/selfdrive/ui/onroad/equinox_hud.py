"""Equinox custom: puts the driving screen of equinox-custom up in place of openpilot's own speed and set speed (the toggle EquinoxHud).

equinox_hud_state.py works out what to show, equinox_hud_draw.py and equinox_trip_summary.py paint it. Whatever goes wrong here ends this screen
until the next drive, and openpilot's own comes back: nothing here may end the UI.
"""
import time

import numpy as np
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient, draw_polygon
from openpilot.system.ui.widgets import Widget

from openpilot.frogpilot.selfdrive.ui.onroad import equinox_hud_draw as draw
from openpilot.frogpilot.selfdrive.ui.onroad.equinox_hud_state import STAGE_COLORS, HudState
from openpilot.frogpilot.selfdrive.ui.onroad.equinox_trip_summary import W as SUMMARY_W, TripSummary
from openpilot.frogpilot.system.ui.lib.frogpilot_animation import draw_pixels

HEADER_H, HEADER_SOLID, HEADER_ALPHA = 420, 252, 115
NEXT_LEVEL = 3, 0, 1, 2           # LOW -> AUTO, MID -> LOW, HIGH -> MID, AUTO -> HIGH

# on the road, m. The path as wide as the car's wheels need, its edges in a colour of their own.
PATH_HALF, PATH_EDGE = 1.35, .15
LANE_LINE_HALF = .05
LEADS_APART = 3.
EDGE_COLORS = [rl.Color(6, 203, 97, 102), rl.Color(52, 255, 20, 89), rl.Color(52, 255, 20, 0)]
TURQUOISE = [rl.Color(0x0A, 0xBA, 0xB5, a) for a in (102, 89, 0)]
BLOCKED = [rl.Color(223, 32, 32, a) for a in (102, 89, 0)]
LEAD_EDGE = rl.Color(17, 17, 17, 255)


def put(sprite, x, y):
  draw_pixels(sprite.pixels, x + sprite.left, y + sprite.top, rl.WHITE)


def gradient(colors):
  return Gradient(start=(0., 1.), end=(0., 0.), colors=colors, stops=[0., .5, 1.])


class EquinoxHud(Widget):
  def __init__(self, summary=None):
    super().__init__()
    self.summary = summary        # a ParkedSummary: while it is up, the boxes it covers are left out
    self.on_bookmark = None
    self._state, self._sheet, self._layout_now = HudState(), None, None
    self._drive = None
    self._failed = False
    self._lead_above = False

  @property
  def on(self):
    return not self._failed and bool(getattr(ui_state.frogpilot_toggles, "equinox_hud", False))

  def new_drive(self):
    """Called at the start of every frame: the first of a drive starts everything afresh."""
    if self._drive != ui_state.started_time:
      self._drive = ui_state.started_time
      self._state, self._sheet, self._failed = HudState(), None, False

  def _fail(self):
    cloudlog.exception("equinox_hud")
    self._failed = True

  def _render(self, rect):
    if not self.on:
      return
    try:
      self._draw(rect)
    except Exception:
      self._fail()

  def _draw(self, rect):
    now, scale = time.monotonic(), rect.height / draw.HEIGHT
    if self._sheet is None or self._sheet.scale != scale:
      self._sheet = draw.Sheet(scale)
    if self._layout_now is None or self._layout_now.w != round(rect.width / scale):
      self._layout_now = draw.Layout(round(rect.width / scale))
    layout, sheet = self._layout_now, self._sheet
    self._state.update(ui_state.sm, now, ui_state.frogpilot_toggles, ui_state.received_since_started("carState"))

    solid, end = round(HEADER_SOLID * scale), round(HEADER_H * scale)
    rl.draw_rectangle(int(rect.x), int(rect.y), int(rect.width), solid, rl.Color(0, 0, 0, HEADER_ALPHA))
    rl.draw_rectangle_gradient_v(int(rect.x), int(rect.y) + solid, int(rect.width), end - solid, rl.Color(0, 0, 0, HEADER_ALPHA), rl.BLANK)

    sheet.frame()
    parked = self.summary is not None and self.summary.shown
    self._draw_lead(rect, scale)
    for sprite in draw.pictures(sheet, self._state, layout, now, time.time(), parked):
      put(sprite, rect.x, rect.y)

  def draw_alert(self, rect, alert):
    """For alert_renderer.py. True: the alert stands in the middle, and the band at the bottom stays away."""
    if not self.on or self._sheet is None or self._layout_now is None:
      return False
    try:
      look = draw.alert_look(alert.alert_type, alert.status) if alert is not None else None
      if look is None:
        self._sheet.drop("alert")
        return False
      box = draw.alert_box(self._sheet, alert.text1, alert.text2, look, self._layout_now)
      if box is not None:
        put(box, rect.x, rect.y)
      return True
    except Exception:
      self._fail()
      return False

  def _draw_lead(self, rect, scale):
    """Beside the mark of the car ahead, which model_renderer.py has just drawn."""
    marker, lead = self.marker, self._state.lead
    if marker is None or not lead.info:
      return
    pill = draw.lead_pill(self._sheet, lead.info, lead.danger)
    if pill is None:
      return
    layout = self._layout_now
    bottom = layout.turn.y - draw.MAP_GAP if draw.turn_shown(self._state.data) else draw.CARD_BOTTOM
    x, top, low = ((v - o) / scale for v, o in zip(marker, (rect.x, rect.y, rect.y), strict=True))
    h, w = (n / scale for n in pill.pixels.shape)
    top, self._lead_above = draw.lead_top(top, low, h, bottom, self._lead_above)
    left = max(12., min(x - w / 2., layout.w - w - 12.))
    put(pill, rect.x + round(left * scale), rect.y + round(top * scale))

  marker = None                   # (middle, top, bottom) of the mark on the car ahead

  @property
  def map_place(self):
    """Where the route map goes, as its right and lower end in the content's own pixels; None while it stays away."""
    if self._layout_now is None or (self.summary is not None and self.summary.shown):
      return None
    return self._layout_now.map_right * self._sheet.scale, self._layout_now.map_bottom * self._sheet.scale

  def draw_border(self, rect):
    """The blinker: the whole border on its side."""
    blink = self._state.blink
    if not self.on or not blink.lit:
      return
    color = rl.Color(*STAGE_COLORS[blink.stage], 255)
    if blink.side & 1:
      rl.draw_rectangle(int(rect.x), int(rect.y), UI_BORDER_SIZE, int(rect.height), color)
    if blink.side & 2:
      rl.draw_rectangle(int(rect.x + rect.width) - UI_BORDER_SIZE, int(rect.y), UI_BORDER_SIZE, int(rect.height), color)

  # *** taps ***

  def press(self, rect, pos):
    """True: a tile took it."""
    if not self.on or self._sheet is None or self._layout_now is None:
      return False
    x, y = (pos.x - rect.x) / self._sheet.scale, (pos.y - rect.y) / self._sheet.scale
    name = next((name for name, box in self._layout_now.tiles().items() if box.x <= x < box.x + box.w and box.y <= y < box.y + box.h), None)
    if name is None:
      return False
    try:
      self._tap(name)
    except Exception:
      cloudlog.exception("equinox_hud: tap")
    return True

  def _tap(self, name):
    params = ui_state.params
    if name == "personality":     # selfdrived reads it again by itself
      personality = log.LongitudinalPersonality
      relaxed = params.get("LongitudinalPersonality", return_default=True) == personality.relaxed
      params.put("LongitudinalPersonality", int(personality.standard if relaxed else personality.relaxed))
    elif name == "pedal":
      level = min(max(params.get("EquinoxPedalLevel", return_default=True), 0), 3)
      params.put("EquinoxPedalLevel", NEXT_LEVEL[level], block=True)
      ui_state.request_toggles_update()
    elif name == "launch":
      params.put_bool("EquinoxLaunchBoost", not params.get_bool("EquinoxLaunchBoost"), block=True)
      ui_state.request_toggles_update()
    elif name == "mark":
      self._state.mark(time.monotonic())
      if self.on_bookmark is not None:
        self.on_bookmark()

  # *** on the road, for model_renderer.py ***

  def draw_path_edges(self, rect, strips):
    steering_only = ui_state.status == UIStatus.EQUINOX_LATERAL
    for strip in strips:
      if strip.size:
        draw_polygon(rect, strip, gradient=gradient(TURQUOISE if steering_only else EDGE_COLORS))

  @staticmethod
  def draw_blocked(rect, lane):
    if lane.size:
      draw_polygon(rect, lane, gradient=gradient(BLOCKED))

  def draw_leads(self, rect, leads, apart):
    """In one plain colour with a dark edge: yellow, orange or red as near as it is. apart: the second is another car."""
    self.marker = None
    for i in (1, 0):
      points = leads[i].glow
      if not points or (i == 1 and not apart):
        continue
      color = rl.Color(*draw.LEAD_COLORS[self._state.lead.danger if i == 0 else 0], 255)
      draw_polygon(rect, np.array(points, np.float32), color)
      for a, b in zip(points, points[1:] + points[:1], strict=True):
        rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 4, LEAD_EDGE)
      if i == 0:
        self.marker = points[1][0], points[1][1], points[0][1]


class ParkedSummary(Widget):
  """The trip summary, over the driving screen and after it over the home screen. main.py asks it first who gets a touch."""

  def __init__(self):
    super().__init__()
    self._summary = TripSummary(ui_state.params)
    self._sheet = draw.Sheet(1., budget=1.)
    self._box = None
    self._held = set()            # fingers that came down on it
    self._failed = False

  @property
  def shown(self):
    return self._summary.shown and not self._failed

  def update(self, rect, enabled):
    """Before the screens below are drawn. rect: what it stands in the middle of."""
    if self._failed:
      return
    try:
      self._summary.update(ui_state.sm, time.monotonic(), ui_state.frogpilot_toggles, ui_state.started, ui_state.received_since_started("carState"))
      self._box = None
      if self.shown:
        scale = (rect.height - 2 * UI_BORDER_SIZE) / draw.HEIGHT
        h = self._summary.heights()[-1]
        self._box = rl.Rectangle(round(rect.x + (rect.width - SUMMARY_W) / 2), round(rect.y + UI_BORDER_SIZE + draw.CARD_BOTTOM * scale - h), SUMMARY_W, h)
      if enabled:
        self._take_touches()
    except Exception:
      cloudlog.exception("equinox_trip_summary")
      self._failed = True

  def _take_touches(self):
    events, left, box = gui_app.mouse_events, [], self._box
    for event in events:
      inside = box is not None and box.x <= event.pos.x < box.x + box.width and box.y <= event.pos.y < box.y + box.height
      if event.left_pressed and inside and self._summary.shown:
        self._held.add(event.slot)
        self._summary.press(event.pos.x - box.x, event.pos.y - box.y, not ui_state.started or self._summary.in_park(ui_state.sm))
      if event.slot not in self._held:
        left.append(event)
      elif event.left_released:
        self._held.discard(event.slot)
    events[:] = left

  def _render(self, _):
    if not self.shown or self._box is None:
      return
    try:
      self._sheet.frame()
      put(self._summary.picture(self._sheet), self._box.x, self._box.y)
    except Exception:
      cloudlog.exception("equinox_trip_summary")
      self._failed = True
