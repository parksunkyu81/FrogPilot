"""Equinox custom: puts up the route map that equinox_map_painter makes in another process, with the car on it, and below it the turn and the
camera ahead. Whatever goes wrong here ends the map until the next start, nothing else on the screen."""
import json
import os
import struct
import time

import numpy as np
import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget

from openpilot.frogpilot.system.equinox_map_painter import FOLDER, HEADER, STATE

TOP, RIGHT, GAP = 45, 30, 12
READ_EVERY_S = .1
TIMEOUT_S = 1.5                   # the painter has stopped
YELLOW = rl.Color(255, 210, 0, 255)
# the car's arrow, pointing up, in two triangles
ARROW = (((0., -22.2), (-14.2, 15.5), (0., 8.)), ((0., -22.2), (0., 8.), (14.2, 15.5)))


class EquinoxRouteMap(Widget):
  def __init__(self, folder=FOLDER):
    super().__init__()
    self._folder = folder
    self._read_t = -1e9
    self._state = {}
    self._textures = {}           # name: (the picture's number, width, height, texture)
    self._failed = False
    self.hud = None               # equinox_hud.py: while it is on, it says where the map goes, and its own boxes have the turn and the camera

  def hide_event(self):
    super().hide_event()
    self._free()

  def _free(self):
    for *_, texture in self._textures.values():
      rl.unload_texture(texture)
    self._textures = {}

  def _render(self, rect):
    if self._failed or not getattr(ui_state.frogpilot_toggles, "equinox_nda", False):
      return
    try:
      self._draw(rect)
    except Exception:
      cloudlog.exception("equinox_route_map")
      self._failed = True
      self._free()

  def _draw(self, rect):
    now = time.monotonic()
    if now - self._read_t >= READ_EVERY_S:
      self._read_t = now
      try:
        with open(os.path.join(self._folder, STATE), "rb") as f:
          self._state = json.load(f)
      except (OSError, ValueError):
        self._state = {}
    if not 0. <= now - self._state.get("t", -1e9) < TIMEOUT_S or not self._state["pictures"]:
      if self._textures:
        self._free()
      return

    hud = self.hud is not None and self.hud.on
    place = self.hud.map_place if hud else None
    if hud and place is None:
      return
    y = rect.y + TOP
    for i, (name, number, width, height) in enumerate(self._state["pictures"]):
      if hud and name != "map":
        continue
      texture = self._texture(name, number, width, height)
      if texture is None:
        continue
      x = rect.x + rect.width - RIGHT - width
      if hud:
        x, y = round(rect.x + place[0] - width), round(rect.y + place[1] - height)
      rl.draw_texture_v(texture, rl.Vector2(x, y), rl.WHITE)
      if i == 0 and self._state["car"] is not None:
        self._draw_car(x, y, *self._state["car"])
      y += height + GAP

  def _texture(self, name, number, width, height):
    """The picture with this number, or while it is not there, the one before."""
    kept = self._textures.get(name)
    if kept is not None and kept[0] == number:
      return kept[3]
    try:
      with open(os.path.join(self._folder, f"equinox_map_{name}.rgba"), "rb") as f:
        data = f.read()
    except OSError:
      return kept[3] if kept else None
    start = struct.calcsize(HEADER)
    number, width, height = struct.unpack_from(HEADER, data)
    if len(data) != start + 4 * width * height:
      return kept[3] if kept else None
    texture = kept[3] if kept else None
    if texture is not None and kept[1:3] != (width, height):
      rl.unload_texture(texture)
      texture = None
    if texture is None:
      texture = rl.load_texture_from_image(rl.Image(None, width, height, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
    rl.update_texture(texture, np.frombuffer(data, np.uint8, offset=start).reshape(height, width, 4).copy())
    self._textures[name] = number, width, height, texture
    return texture

  @staticmethod
  def _draw_car(left, top, x, y, way_x, way_y, size):
    """(way_x, way_y): the way the car goes on the picture."""
    def at(px, py, k):
      px, py = px * k, py * k
      return rl.Vector2(left + x - px * way_y - py * way_x, top + y + px * way_x - py * way_y)

    rl.draw_circle_v(rl.Vector2(left + x, top + y), 24. * size, rl.Color(255, 210, 0, 70))
    for k, color in ((size * 1.12, rl.BLACK), (size, YELLOW)):
      for triangle in ARROW:
        rl.draw_triangle(*(at(px, py, k) for px, py in triangle), color)
