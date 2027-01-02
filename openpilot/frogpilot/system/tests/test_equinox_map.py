"""Equinox custom: the route map (equinox_map_painter.py and what it draws with)."""
import json
import struct

from types import SimpleNamespace as N

import numpy as np

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.system import equinox_map_draw as draw
from openpilot.frogpilot.system import equinox_map_painter as mp
from openpilot.frogpilot.system import equinox_map_picture as pictures
from openpilot.frogpilot.system.equinox_map_files import MapFiles, inside, load_route
from openpilot.frogpilot.system.equinox_route_map import ROUTE_FILE
from openpilot.frogpilot.system.tests import equinox_map_case as case


def navi(length, s, **values):
  return N(**{"miniMapValid": True, "routeMapVersion": 1, "routeMapProgress": s, "routeMapLength": length, "goPosDist": int(length - max(s, 0.)),
              "goPosTime": 500, "tbtMainText": "", "atcType": "none", "xDistToTurn": 0., "xTurnInfo": -1, "posRoadName": "", "turnMemoryStart": 0,
              "sectionLeftDist": 0, "sectionLimitSpeed": 0, "bumpLeftDist": 0, "camLimitSpeedLeftDist": 0, "camLimitSpeed": 0, "camFromMemory": False,
              **values})


class Screen:
  def __init__(self, folder, route=True):
    self.folder = folder
    self.length = case.town(folder) if route else 1000.
    self.painter = mp.Painter(MapFiles(str(folder)), lambda: load_route(str(folder / "route_map.bin")), thread=False)
    self.out, self.t = mp.Output(str(folder)), 100.

  def go(self, s, steps=1, change=(0, 0), **values):
    for _ in range(steps):
      self.t += .1
      self.shown, self.car = self.painter.update(self.t, navi(self.length, s, **values), *change, self.out)
    return self

  def picture(self, name="map"):
    data = (self.folder / f"equinox_map_{name}.rgba").read_bytes()
    number, w, h = struct.unpack_from(mp.HEADER, data)
    assert [name, number, w, h] in self.shown
    return np.frombuffer(data, np.uint8, offset=12).reshape(h, w, 4).astype(int)


def has(picture, color, x, y):
  return np.abs(picture[round(y), round(x), :3] - color).max() <= 2


def test_lines_and_areas_cover_what_they_should():
  line = draw.stroke([np.array([[20., 30.], [80., 30.]])], 10., 100, 60)
  assert abs(line.sum() - (60. * 10. + np.pi * 25.)) < 25. and line[30, 50] == 1. and line[36, 50] == 0.
  assert abs(draw.stroke([np.array([[-1e6, 30.], [1e6, 30.]])], 4., 100, 60).sum() - 400.) < 40.
  assert draw.stroke([np.array([[200., 30.], [300., 30.]])], 4., 100, 60).sum() == 0.
  ring = draw.fill([np.array(case.square(10, 10, 40)), np.array(case.square(20, 20, 20))], 100, 60)
  assert abs(ring.sum() - 1200.) < 10. and ring[30, 30] == 0. and ring[15, 15] == 1.
  assert abs(draw.fill([np.array(case.square(-500, -500, 1000))], 100, 60).sum() - 6000.) < 1.


def test_korean_letters():
  font = draw.font()
  assert font.width("가나다", 100.) == pytest.approx(3 * 92.) and font.shorten("가나다라마바사", 50., 200.).endswith("…")
  for char in "가힣뷁A1%▶◀·":
    (coverage, left, top), advance = font.glyph(char, 40)
    assert .01 < coverage.sum() / (40. * 40.) < .8 and -3 <= left < advance and -45 < top < 5, char
  assert font.glyph(" ", 40)[0] is None
  canvas = draw.Canvas(100, 60)
  canvas.text(95, 50, "가나\U0001f600", 40, (255, 255, 255))         # over the edge, and a letter it does not have


def test_the_whole_route(tmp_path):
  screen = Screen(tmp_path)
  screen.go(750., 45, tbtMainText="가상시청")
  p, line = screen.picture(), screen.painter.whole.driven.line
  assert p.shape == (510, 634, 4) and p[0, 0, 3] == 0 and p[255, 317, 3] == 255
  assert has(p, pictures.DRIVEN, *(line[0] * .7 + line[1] * .3)) and has(p, pictures.AHEAD, *(line[-2] * .5 + line[-1] * .5))
  assert has(p, pictures.START, *line[0]) and has(p, pictures.GOAL, *line[-1])
  assert screen.car[:2] == pytest.approx(list((line[0] + line[1]) / 2.), abs=.1) and screen.car[2:4] == pytest.approx([0., -1.], abs=1e-3)
  assert screen.painter.whole.goal == "가상시청" and screen.painter.whole.texts(750.) == ("0.8 / 7.4 km", "10%")


def test_painted_only_when_something_changes(tmp_path):
  screen = Screen(tmp_path).go(750., 20)
  number = screen.shown[0][1]
  assert screen.go(752., 20).shown[0][1] == number
  assert screen.go(1200.).shown[0][1] > number


def test_not_on_the_route_yet(tmp_path):
  screen = Screen(tmp_path).go(-1., 20, atcType="turn left", xDistToTurn=100.)
  assert screen.car is None and len(screen.shown) == 1 and screen.painter.whole.texts(-1.)[1] == ""


def test_names_on_the_map(tmp_path, monkeypatch):
  names = []
  text = draw.Canvas.text
  monkeypatch.setattr(draw.Canvas, "text", lambda self, x, y, string, *args: (names.append(string), text(self, x, y, string, *args)))
  screen = Screen(tmp_path).go(100., 20)
  assert {"출발", "도착", "역삼1동", "강변동", "중앙대로", "가상시"} <= set(names)
  names.clear()
  screen.go(1900., 20, atcType="turn left", xDistToTurn=500., posRoadName="시청로")
  assert "중앙대로" in names and "시청로" not in names and "역삼1동" in names and "역삼동" not in names


def test_closer_before_a_turn(tmp_path):
  screen = Screen(tmp_path).go(1900., 20, atcType="turn left", xDistToTurn=500.)
  zoom = screen.painter.zoom
  assert zoom is not None and screen.car[4] == 1.5 and zoom.scale > screen.painter.whole.scale
  assert screen.car[3] < -.99                                            # the way it comes to the turn is up
  p = screen.picture()
  assert has(p, pictures.ORANGE, *zoom.driven.at(2400.)[0]) and has(p, pictures.AHEAD, *zoom.driven.at(2300.)[0])
  screen.go(2200., 40, atcType="turn left", xDistToTurn=200.)
  nearer = screen.painter.zoom
  assert nearer.scale > zoom.scale and has(screen.picture(), pictures.DRIVEN, *nearer.driven.at(2170.)[0])
  screen.go(2450., 20)
  assert screen.car[4] == 1.5                                            # a little longer after it
  assert screen.go(2500., 20).car[4] == 1. and screen.painter.zoom is None


def test_when_the_closer_view_comes_and_goes():
  tracker, t, seen = mp.ZoomTracker(), 0., []
  for dist in range(800, -60, -2):
    t += .1
    tracker.update(t, "fork right", float(dist), 3 if 300 > dist > 250 else 0, 2)
    seen.append((dist, tracker.build, tracker.show, tracker.changing))
  assert max(d for d, build, *_ in seen if build) == 700 and 485 <= max(d for d, _, show, _ in seen if show) <= 500
  assert [d for d, _, _, changing in seen if changing][0] == 298 and -62 < min(d for d, _, show, _ in seen if show) <= -28
  tracker.update(t, "atc left", 100., 0, 0)
  for _ in range(8):
    t += .1
    tracker.update(t, "atc left", 100., 0, 0)
  assert tracker.show
  tracker.update(t, "atc left canceled", 100., 0, 0)
  assert not tracker.show
  tracker.update(t + .1, "atc left right", 100., 0, 0)
  assert not tracker.known


def test_a_long_route_on_the_coarse_map(tmp_path):
  screen = Screen(tmp_path)
  screen.length = case.write_route(tmp_path / "route_map.bin", [(0., 0.), (60000., 90000.), (100000., 200000.)], 2)
  p = screen.go(0., 20, routeMapVersion=2).picture()
  assert has(p, pictures.LAND_COLOR, 600, 300) and has(p, pictures.GROUND, 250, 90)


def test_without_map_files_there_is_the_route(tmp_path):
  case.write_route(tmp_path / "route_map.bin", case.ROUTE)
  screen = Screen(tmp_path, route=False)
  screen.length = 7400.
  p = screen.go(100., 20).picture()
  assert has(p, pictures.AHEAD, *screen.painter.whole.driven.line[3])


def test_broken_files_leave_the_rest(tmp_path):
  screen = Screen(tmp_path)
  for name in ("minimap_kr.bin", "places_kr.bin", "dongs_kr.bin", "overview_kr.bin"):
    path = tmp_path / name
    path.write_bytes(path.read_bytes()[:len(path.read_bytes()) // 2])
  assert screen.go(100., 20).picture().shape == (510, 634, 4)
  (tmp_path / "route_map.bin").write_bytes(b"RMAP")
  assert screen.go(100., 20, routeMapVersion=5).shown == []


def test_a_new_route_takes_the_old_ones_place(tmp_path):
  screen = Screen(tmp_path).go(100., 20)
  screen.length = case.write_route(tmp_path / "route_map.bin", case.ROUTE[:3], 2)
  assert screen.go(100., 20, routeMapVersion=2).painter.whole.version == 2 and screen.shown


def test_the_phone_sends_no_route(tmp_path):
  screen = Screen(tmp_path, route=False)
  assert screen.go(-1., miniMapValid=False).shown[0][0] == "map" and screen.car is None
  assert screen.go(-1., miniMapValid=False, goPosDist=0).shown == []


@pytest.mark.parametrize("values, rows", [
  ({"xTurnInfo": 1, "xDistToTurn": 1234.}, [("◀ 좌회전", "1.2 km")]),
  ({"xTurnInfo": 2, "xDistToTurn": 84., "turnMemoryStart": 2}, [("▶ 우회전 · 기억한 곳", "80 m")]),
  ({"camLimitSpeed": 60, "camLimitSpeedLeftDist": 300}, [("카메라 60", "300 m")]),
  ({"camLimitSpeed": 60, "camLimitSpeedLeftDist": 300, "camFromMemory": True}, [("기억한 카메라 60", "300 m")]),
  ({"camLimitSpeed": 60, "camLimitSpeedLeftDist": 300, "bumpLeftDist": 100}, [("방지턱", "100 m")]),
  ({"camLimitSpeed": 60, "camLimitSpeedLeftDist": 300, "sectionLeftDist": 2500, "sectionLimitSpeed": 80}, [("구간단속 80", "2.5 km")]),
  ({}, [])])
def test_the_turn_and_the_camera_ahead(tmp_path, values, rows):
  screen = Screen(tmp_path, route=False).go(-1., miniMapValid=False, goPosDist=0, **values)
  assert [(text, dist) for text, _, dist in mp.info_rows(navi(1000., 0., **values))] == rows
  assert [name for name, *_ in screen.shown] == (["info"] if rows else [])


def test_the_destinations_name():
  goal = mp.Goal()
  assert goal.update(0., navi(5000., 100., tbtMainText="시청")) == "" and goal.update(2., navi(5000., 100., tbtMainText="시청")) == ""
  assert goal.update(3.5, navi(5000., 100., tbtMainText="시청")) == "시청" and goal.update(9., navi(5000., 100., tbtMainText="안심주행")) == "시청"
  assert goal.update(10., navi(5000., 100., routeMapVersion=2)) == ""


def test_inside_an_area_with_a_hole():
  rings = [np.array(case.square(0, 0, 10), float), np.array(case.square(4, 4, 2), float)]
  assert inside(rings, [(1., 1.), (5., 5.), (11., 5.)]).tolist() == [True, False, False]


def test_what_the_screen_reads(tmp_path):
  screen = Screen(tmp_path).go(100., 20)
  screen.out.state(screen.t, screen.shown, screen.car)
  state = json.loads((tmp_path / mp.STATE).read_text())
  assert state["pictures"] == [list(screen.shown[0])] and len(state["car"]) == 5 and not list(tmp_path.glob("*.new"))
  assert ROUTE_FILE


TestEquinoxMap = pytest.collect(globals())
