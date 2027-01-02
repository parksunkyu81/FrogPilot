"""Equinox custom: putting up the route map that another process has painted."""
import os

os.environ["RAYLIB_BACKEND"] = "headless"

import json
import struct
import tempfile

from pathlib import Path
from types import SimpleNamespace as N
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.frogpilot.selfdrive.ui.onroad import equinox_route_map as erm
from openpilot.frogpilot.system.equinox_map_painter import HEADER, STATE
from openpilot.selfdrive.ui.ui_state import ui_state

RECT = N(x=30., y=30., width=2100., height=1020.)


class TestEquinoxRouteMap(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.folder = Path(folder.name)
    self.rl = mock.MagicMock()
    self.rl.Vector2 = lambda x, y: (x, y)
    self.rl.load_texture_from_image.side_effect = lambda _: object()
    self.now = 100.
    for patch in (mock.patch.object(erm, "rl", self.rl), mock.patch.object(erm.time, "monotonic", lambda: self.now),
                  mock.patch.object(ui_state, "frogpilot_toggles", N(equinox_nda=True), create=True)):
      patch.start()
      self.addCleanup(patch.stop)
    self.map = erm.EquinoxRouteMap(str(self.folder))

  def paint(self, pictures, car=None, t=None):
    for name, number, w, h in pictures:
      (self.folder / f"equinox_map_{name}.rgba").write_bytes(struct.pack(HEADER, number, w, h) + bytes(4 * w * h))
    (self.folder / STATE).write_text(json.dumps({"t": self.now if t is None else t, "pictures": pictures, "car": car}))

  def draw(self):
    self.now += .2
    self.rl.draw_texture_v.reset_mock()
    self.rl.draw_triangle.reset_mock()
    self.map._render(RECT)
    return [call.args[1] for call in self.rl.draw_texture_v.call_args_list]

  def test_pictures_below_each_other_at_the_right(self):
    self.paint([["map", 1, 634, 510], ["info", 2, 634, 90]], [100., 200., 0., -1., 1.])
    left = 30. + 2100. - erm.RIGHT - 634
    assert self.draw() == [(left, 30. + erm.TOP), (left, 30. + erm.TOP + 510 + erm.GAP)]
    tip, one, other = self.rl.draw_triangle.call_args_list[-1].args[:3]
    assert tip[0] == left + 100. and tip[1] < 30. + erm.TOP + 200. < one[1]                # it points up
    for call in self.rl.draw_triangle.call_args_list:                                      # raylib shows one side of a triangle only
      a, b, c = call.args[:3]
      assert (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) < 0.
    assert other

  def test_a_picture_is_read_once(self):
    self.paint([["map", 1, 634, 510]])
    for _ in range(5):
      self.paint([["map", 1, 634, 510]])
      self.draw()
    assert self.rl.update_texture.call_count == 1 and self.rl.load_texture_from_image.call_count == 1
    self.paint([["map", 2, 634, 510]])
    self.draw()
    assert self.rl.update_texture.call_count == 2 and self.rl.load_texture_from_image.call_count == 1
    self.paint([["map", 3, 634, 76]])
    self.draw()
    assert self.rl.load_texture_from_image.call_count == 2 and self.rl.unload_texture.call_count == 1

  def test_nothing_when_the_painter_stopped_or_it_is_off(self):
    self.paint([["map", 1, 634, 510]])
    assert self.draw()
    self.now += 5.
    assert not self.draw() and self.rl.unload_texture.call_count == 1
    self.paint([["map", 1, 634, 510]])
    with mock.patch.object(ui_state, "frogpilot_toggles", None):
      assert not self.draw()
    (self.folder / STATE).write_text("{")
    assert not self.draw()

  def test_a_half_picture_is_not_shown(self):
    self.paint([["map", 1, 634, 510]])
    (self.folder / "equinox_map_map.rgba").write_bytes(struct.pack(HEADER, 1, 634, 510) + bytes(10))
    assert not self.draw()

  def test_a_failure_ends_only_the_map(self):
    self.paint([["map", 1, 634, 510]])
    self.rl.update_texture.side_effect = ValueError
    assert not self.draw() and not self.draw()
    assert self.rl.update_texture.call_count == 1
