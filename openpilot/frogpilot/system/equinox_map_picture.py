"""Equinox custom: the pictures of the route map. From equinox-custom's equinox_route_map.cc, with its sizes and colours.

  Whole    the whole route, north up, with the roads under it and the names of roads and places around it
  Zoom     the stretch before a fork or turn, the way the car comes to it up; it stands still while the car drives into it
"""
import math

import numpy as np

from openpilot.frogpilot.system.equinox_map_draw import Canvas, font, rounded
from openpilot.frogpilot.system.equinox_map_files import BORDERS, LAND, MOTORWAY, PRIMARY, TILE, TRUNK, inside

WIDTH, HEIGHT = 634, 510
RADIUS = 18
STRIP_H = 76                      # at the bottom of Whole: kilometres and percent
PAD_X, PAD_T, PAD_B = 26, 24, STRIP_H + 10
MAX_TILES = 2500                  # a longer route is drawn on the coarse map

GROUND, LAND_COLOR, BORDER = (18, 22, 28), (60, 68, 82), (105, 112, 126)
BUILDING, BUILDING_ALPHA = (60, 66, 76), 120
AHEAD, DRIVEN, EDGE, EDGE_ALPHA = (40, 170, 255), (60, 220, 120), (0, 0, 0), 170
WHITE, TAG_GROUND, TAG_ALPHA, INK = (255, 255, 255), (12, 15, 20), 235, (12, 15, 20)
START, GOAL, ORANGE = (0, 150, 70), (230, 60, 60), (255, 140, 0)
ROAD_NAME, PLACE_NAME, DONG_NAME = (255, 214, 120), (235, 240, 246), (190, 196, 206)
# by OSM class, 0 motorway .. 6 service
ROAD_COLORS = ((200, 160, 90), (175, 160, 120), (150, 150, 150), (120, 124, 132), (95, 100, 110), (70, 76, 86), (58, 63, 72))
ROAD_WIDTHS = (3., 3., 2., 2., 1., 1., 1.)
ZOOM_ROAD_WIDTHS = (16., 14., 12., 10., 8., 6., 4.)
ROUTE_W, ROUTE_EDGE_W = 12., 18.
ZOOM_ROUTE_W, ZOOM_EDGE_W = 16., 22.

ZOOM_AFTER_M = 100.
ZOOM_MAX_SCALE = 1.2              # px per metre
ZOOM_PAD = 40
BADGE_SIZE, BADGE_H = 35, 52
BADGE_TEXTS = CHANGING, CHANGED, TO_RIGHT, TO_LEFT = "차선변경 중", "차선변경 끝", "오른쪽 차로로 ▶", "◀ 왼쪽 차로로"


class View:
  """From metres to pixels, turned by the angle so that it points up."""

  def __init__(self, scale, centre, at, angle=0.):
    self.scale, self.centre, self.at = scale, np.asarray(centre, np.float64), np.asarray(at, np.float64)
    c, s = math.cos(angle), math.sin(angle)
    self.turn = np.array([[c, -s], [-s, -c]])           # (x right, y down) of (east, north); its own inverse is the transpose

  def px(self, m):
    return (np.asarray(m, np.float64) - self.centre) @ self.turn.T * self.scale + self.at

  def m(self, px):
    return (np.asarray(px, np.float64) - self.at) / self.scale @ self.turn + self.centre


def corners(view):
  m = view.m([(0, 0), (WIDTH, 0), (0, HEIGHT), (WIDTH, HEIGHT)])
  return m.min(0), m.max(0)


def _meets(points, margin):
  return (points.max(0) >= -margin).all() and (points.min(0) <= (WIDTH + margin, HEIGHT + margin)).all()


def draw_ground(canvas, files, route, view, zoom=False):
  """The map under the route. Returns the named roads in it: (class, name, pixels)."""
  low, high = (route.to_lonlat(c) for c in corners(view))
  m_per_px = 1. / view.scale
  if np.prod(np.floor(high / TILE) - np.floor(low / TILE) + 1) > MAX_TILES:
    if not zoom:
      def shown(kind):
        return [view.px(route.to_m(p)) for p in files.overview(kind, low, high)]
      canvas.areas(shown(LAND), LAND_COLOR)
      canvas.lines(shown(BORDERS), 1.5, BORDER, 150)
      if m_per_px < 250.:                                # else they are a tangle
        canvas.lines(shown(PRIMARY), 1.2, ROAD_COLORS[2])
      canvas.lines(shown(TRUNK), 1.8, ROAD_COLORS[1])
      canvas.lines(shown(MOTORWAY), 2.5, ROAD_COLORS[0])
    return []

  max_class = next((c for limit, c in ((5., 6), (15., 5), (40., 4), (100., 3)) if m_per_px < limit), 2)
  roads, areas = files.tiles(low, high, max_class, buildings=not zoom and m_per_px < 30.)
  areas = [p for p in (view.px(route.to_m(a)) for a in areas) if _meets(p, 0.)]
  canvas.areas(areas, BUILDING, BUILDING_ALPHA)
  by_class, named = [[] for _ in range(7)], []
  for kind, name, points in roads:
    points = view.px(route.to_m(points))
    if not _meets(points, 20.):
      continue
    if name:
      named.append((kind, name, points))
    if kind <= max_class:
      by_class[kind].append(points)
  for kind in range(6, -1, -1):
    canvas.lines(by_class[kind], (ZOOM_ROAD_WIDTHS if zoom else ROAD_WIDTHS)[kind], ROAD_COLORS[kind])
  return named


def spaced(line, step):
  """Points along a line, this far apart."""
  d = np.hypot(*np.diff(line, axis=0).T)
  along = np.concatenate(([0.], np.cumsum(d)))
  at = np.arange(0., along[-1], step)
  return np.stack([np.interp(at, along, line[:, 0]), np.interp(at, along, line[:, 1])], 1) if len(at) else line[:1]


def distances(points, line):
  """Each point's distance to a line."""
  a, d = line[:-1], np.diff(line, axis=0)
  p = points[:, None] - a
  t = np.clip((p * d).sum(2) / np.maximum((d * d).sum(1), 1e-9), 0., 1.)
  return np.hypot(*(p - t[..., None] * d).transpose(2, 0, 1)).min(1)


class Labels:
  """Names that keep off the route and each other. What finds no free spot is left out."""

  def __init__(self, canvas, line, bottom):
    self.canvas, self.bottom = canvas, bottom
    self.route = np.concatenate((spaced(line, 4.), line[-1:]))
    self.taken = [(x - 13., y - 13., x + 13., y + 13.) for x, y in (line[0], line[-1])]

  def free(self, x0, y0, x1, y1, pad):
    if x0 < 8 or y0 < 8 or x1 > WIDTH - 8 or y1 > self.bottom - 4:
      return False
    if any(x0 - pad < b and a < x1 + pad and y0 - pad < d and c < y1 + pad for a, c, b, d in self.taken):
      return False
    return not ((self.route > (x0 - 12, y0 - 12)) & (self.route < (x1 + 12, y1 + 12))).all(1).any()

  def name(self, text, size, color, height, centres, pad):
    """At the first of the centres with room."""
    w = font().width(text, size) + 2.
    for x, y in centres:
      box = x - w / 2., y - height / 2., x + w / 2., y + height / 2.
      if self.free(*box, pad):
        self.taken.append(box)
        self.canvas.text(box[0] + 1., y + .42 * size, text, size, color, INK, 6.)
        return True
    return False

  def tag(self, point, kind, name, color):
    """Where the route starts or ends: the nearest free spot, with a line to the point."""
    f, h = font(), 46
    name = f.shorten(name, 37, 300.)
    w1 = f.width(kind, 28) + 20.
    w = w1 + (f.width(name, 37) + 22. if name else 0.)
    x, y = (g.ravel() for g in np.meshgrid(np.arange(9., WIDTH - 9. - w, 6.), np.arange(9., self.bottom - 4. - h, 6.)))
    near = np.stack([np.clip(point[0], x, x + w), np.clip(point[1], y, y + h)], 1)
    d = np.hypot(*(near - point).T)
    for i in np.argsort(d, kind="stable"):
      if d[i] >= 220.:
        return
      if self.free(x[i], y[i], x[i] + w, y[i] + h, 2.):
        break
    else:
      return
    left, top = x[i], y[i]
    self.taken.append((left, top, left + w, top + h))
    if d[i] > 34.:
      self.canvas.lines([[near[i], point]], 3., color)
    self.canvas.box(left, top, w, h, 12, TAG_GROUND, TAG_ALPHA, color, 3.)
    self.canvas.box(left, top, w1, h, 12, color)
    self.canvas.text(left + 10., top + h / 2. + .42 * 28, kind, 28, WHITE)
    self.canvas.text(left + w1 + 11., top + h / 2. + .42 * 37, name, 37, WHITE)

  def roads(self, named):
    """Up to three of the roads the route runs on, the longest first."""
    best, kinds, hit = np.full(len(self.route), 2.), np.full(len(self.route), 9), np.full(len(self.route), -1)
    for i, (kind, _, line) in enumerate(named):
      near = np.flatnonzero(((self.route >= line.min(0) - 3) & (self.route <= line.max(0) + 3)).all(1))
      if len(near):
        d = distances(self.route[near], line)
        closer = (d < 2.2) & ((np.round(d) < np.round(best[near])) | ((np.round(d) == np.round(best[near])) & (kind < kinds[near])))
        best[near[closer]], kinds[near[closer]], hit[near[closer]] = d[closer], kind, i
    spots = {}
    for k in np.flatnonzero(hit >= 0):
      spots.setdefault(named[hit[k]][1], []).append(int(k))
    used = 0
    for name, at in sorted(spots.items(), key=lambda s: -len(s[1])):
      if used >= 3 or len(at) < 14:                      # 56 px of the route
        break
      w, h, middle = font().width(name, 32) + 2., 36., at[len(at) // 2]
      sides = (0., 16. + h / 2.), (0., -16. - h / 2.), (18. + w / 2., 0.), (-18. - w / 2., 0.)
      used += self.name(name, 32, ROAD_NAME, h, (self.route[k] + s for k in sorted(at, key=lambda k: abs(k - middle)) for s in sides), 4.)

  def places(self, places, scale, seen):
    """places: (rank, name, pixel). Cities, and what is near the route, the bigger first; on a map of over 50 km cities only."""
    wide = WIDTH / scale > 50000.
    found = []
    for rank, name, at in places:
      if (wide and rank != 0) or not (0 <= at[0] <= WIDTH and 0 <= at[1] <= self.bottom):
        continue
      d = np.hypot(*(self.route - at).T).min()
      if rank != 0 and d >= 90.:
        continue
      order = rank * 2 + 1
      for ending in ("특별자치시", "특별시", "광역시") if wide else ():
        if name.endswith(ending) and name != ending:
          name, order = name.removesuffix(ending), 0
          break
      found.append((order, d, name, at))
    shifts = ((0, 0), (0, -22), (0, 22), (-40, 0), (40, 0), (-40, -22), (40, -22), (-40, 22), (40, 22), (-70, 0), (70, 0), (0, -40), (0, 40))
    shown = 0
    for order, _, name, at in sorted(found, key=lambda f: f[:2]):
      if shown >= (14 if wide else 12):
        break
      big = order == 0 if wide else order <= 3
      if name not in seen and self.name(name, 38 if big else 33, PLACE_NAME, 36. if wide and not big else 40., [at + s for s in shifts], 6.):
        seen.add(name)
        shown += 1

  def zoom_roads(self, named, own, point):
    """Up to four, about 170 px from the junction, which they would cover; the car's own is on the screen already."""
    lines = {}
    for kind, name, line in named:
      if name != own:
        best, points = lines.get(name, (9, []))
        lines[name] = min(best, kind), [*points, spaced(line, 10.)]
    used = 0
    for name, (_, points) in sorted(lines.items(), key=lambda s: (s[1][0], s[0])):
      if used >= 4:
        break
      points = np.concatenate(points)
      points = points[((points > 0.) & (points < (WIDTH, HEIGHT))).all(1)]
      points = points[np.argsort(np.abs(np.hypot(*(points - point).T) - 170.), kind="stable")]
      used += self.name(name, 41, ROAD_NAME, 46., (p + (0., dy) for p in points for dy in (0., -46., 46.)), 4.6)

  def zoom_dongs(self, dongs, seen):
    """Up to four, each inside its own boundary."""
    x, y = np.meshgrid(np.arange(20., WIDTH - 20, 12.), np.arange(20., self.bottom - 16, 12.))
    grid = np.stack([x.ravel(), y.ravel()], 1)
    found = [(name, grid[inside(rings, grid)]) for name, rings in dongs]
    used = 0
    for name, points in sorted(found, key=lambda f: -len(f[1])):
      if used >= 4 or len(points) < 30:                  # a sliver of it
        break
      points = points[np.argsort(np.hypot(*(points - points.mean(0)).T), kind="stable")]
      if self.name(name, 41, DONG_NAME, 48., points, 6.9):
        seen.add(name)
        used += 1

  def zoom_places(self, places, seen):
    """Up to three that no 동 says already (역삼동 beside 역삼1동)."""
    used = 0
    for _, name, at in sorted(places, key=lambda p: p[0]):
      base = name[:-1] if name.endswith("동") and len(name) > 2 else name
      if used < 3 and 0 <= at[0] <= WIDTH and 0 <= at[1] <= self.bottom and not any(s.startswith(base) for s in seen):
        used += self.name(name, 38, PLACE_NAME, 46., [at + (0., dy) for dy in (0., -33., 33., -66., 66.)], 6.9)


_shape = {}


def framed(canvas, edge=True):
  """The picture as RGBA with round corners and a thin light edge."""
  size = canvas.w, canvas.h
  if size not in _shape:
    whole = rounded(*size, 0, 0, *size, RADIUS)
    _shape[size] = whole, whole - rounded(*size, 2, 2, size[0] - 4, size[1] - 4, RADIUS - 2)
  whole, rim = _shape[size]
  if edge:
    canvas.paint(rim, WHITE, 80)
  out = np.empty((canvas.h, canvas.w, 4), np.uint8)
  out[..., :3] = np.clip(canvas.rgb + .5, 0, 255)
  out[..., 3] = whole * 255. + .5
  return out


class Driven:
  """A picture whose driven part is painted over as the car goes on."""

  def __init__(self, canvas, line, cum, width, start):
    self.base, self.line, self.cum, self.width, self.start = canvas, line, cum, width, start
    self.canvas, self.s = None, start

  def at(self, s):
    """(pixel, the way it goes there)"""
    s = min(max(s, self.cum[0]), self.cum[-1])
    k = min(max(int(np.searchsorted(self.cum, s, "right")) - 1, 0), len(self.cum) - 2)
    gap = self.cum[k + 1] - self.cum[k]
    way = self.line[k + 1] - self.line[k]
    return self.line[k] + way * ((s - self.cum[k]) / gap if gap > 0. else 0.), way

  def upto(self, s):
    """A copy of the picture with what was driven."""
    s = min(max(s, self.cum[0]), self.cum[-1])
    if self.canvas is None or s < self.s - 1.:
      self.canvas, self.s = Canvas(self.base.w, self.base.h), self.start
      self.canvas.rgb[:] = self.base.rgb
    if s > self.s:
      between = (self.cum > self.s) & (self.cum < s)
      self.canvas.lines([np.concatenate((self.at(self.s)[0][None], self.line[between], self.at(s)[0][None]))], self.width, DRIVEN)
      self.s = s
    out = Canvas(1, 1)
    out.w, out.h, out.rgb = self.base.w, self.base.h, self.canvas.rgb.copy()
    return out


class Whole:
  def __init__(self, files, route, goal="", details=True):
    """details: with the map and the names, which take a moment on a long route."""
    self.version, self.goal, self.length = route.version, goal, max(route.length, 1.)
    low, high = route.xy.min(0), route.xy.max(0)
    w, h = WIDTH - 2 * PAD_X, HEIGHT - PAD_T - PAD_B
    self.scale = float((np.array((w, h)) / np.maximum(high - low, 50.)).min())
    view = View(self.scale, (low + high) / 2., (PAD_X + w / 2., PAD_T + h / 2.))
    canvas, line = Canvas(WIDTH, HEIGHT, GROUND), view.px(route.xy)
    named = draw_ground(canvas, files, route, view) if details else []
    canvas.lines([line], ROUTE_EDGE_W, EDGE, EDGE_ALPHA)
    canvas.lines([line], ROUTE_W, AHEAD)
    if details:
      self._names(canvas, files, route, view, line, named, goal)
    canvas.disc(*line[-1], 11., GOAL, WHITE, 3.)
    self.start = line[0]
    self.driven = Driven(canvas, line, route.cum, ROUTE_W, 0.)

  @staticmethod
  def _names(canvas, files, route, view, line, named, goal):
    low, high = corners(view)
    places = [(rank, name, route.to_m(at)) for rank, name, at in files.places(route.to_lonlat(low - 5000.), route.to_lonlat(high + 5000.))]

    def name_of(end):
      dong = files.dong_at(route.to_lonlat(end))
      near = [(np.hypot(*(at - end)), name) for rank, name, at in places if rank >= 2]
      return dong or min([n for n in near if n[0] < 5000.], default=(0., ""))[1]
    first, last = name_of(route.xy[0]), name_of(route.xy[-1])
    labels = Labels(canvas, line, HEIGHT - STRIP_H)
    labels.tag(line[-1], "도착", goal or last, GOAL)
    labels.tag(line[0], "출발", first, START)
    labels.roads(named)
    labels.places([(rank, name, view.px(at)) for rank, name, at in places], view.scale, {first, last})

  def texts(self, s):
    """s: metres along the route, below 0 while the car is not on it."""
    if s < 0.:
      return f"위치 확인 중 · {self.length / 1000.:.1f} km", ""
    return f"{s / 1000.:.1f} / {self.length / 1000.:.1f} km", f"{min(s / self.length, 1.) * 100.:.0f}%"

  def picture(self, s):
    canvas = self.driven.upto(s)
    canvas.disc(*self.start, 11., START, WHITE, 3.)
    fade = np.zeros((HEIGHT, WIDTH), np.float32)         # the map shows through, only a little darker under the text
    fade[-STRIP_H:] = np.linspace(0., 1., STRIP_H, dtype=np.float32)[:, None]
    canvas.paint(fade, (10, 12, 16), 130)
    km, percent = self.texts(s)
    size = next((n for n in range(56, 40, -2) if font().width(km, n) + 20. + font().width(percent, n) <= WIDTH - 56), 40)
    base = HEIGHT - STRIP_H / 2. + .37 * size
    canvas.text(28, base, km, size, WHITE, (10, 12, 16), 7.)
    canvas.text(WIDTH - 28 - font().width(percent, size), base, percent, size, AHEAD, (10, 12, 16), 7.)
    return framed(canvas)


class Zoom:
  def __init__(self, files, route, number, point_s, back, own_road=""):
    """number: the instruction's (ZoomTracker.id). point_s: the turn, in metres along the route, shown from `back` metres before it."""
    self.version, self.number, self.point_s, self.back = route.version, number, point_s, back
    s0, s1 = (min(max(s, 0.), route.length) for s in (point_s - back, point_s + ZOOM_AFTER_M))
    between = (route.cum > s0) & (route.cum < s1)
    stretch = np.concatenate((route.at(s0)[None], route.xy[between], route.at(s1)[None]))
    cum = np.concatenate(([s0], route.cum[between], [s1]))

    way = route.at(max(s0, point_s - 20.)) - stretch[0]
    angle = math.atan2(way[0], way[1])
    turned = View(1., (0., 0.), (0., 0.), angle).px(stretch)
    low, high = turned.min(0), turned.max(0)
    w, h = WIDTH - 2 * ZOOM_PAD, HEIGHT - 2 * ZOOM_PAD
    self.scale = min(float((np.array((w, h)) / np.maximum(high - low, 50.)).min()), ZOOM_MAX_SCALE)
    centre = View(1., (0., 0.), (0., 0.), angle).m((low + high) / 2.)
    view = View(self.scale, centre, (WIDTH / 2., HEIGHT / 2.), angle)

    canvas = Canvas(WIDTH, HEIGHT, GROUND)
    named = draw_ground(canvas, files, route, view, zoom=True)
    # the route goes on to the edge of the picture
    near = (route.cum >= s0 - 3000.) & (route.cum <= s1 + 3000.)
    line, point = view.px(route.xy[near]), view.px(route.at(point_s))
    shown = view.px(stretch)
    canvas.lines([line], ZOOM_EDGE_W, EDGE, EDGE_ALPHA)
    canvas.lines([line], ZOOM_ROUTE_W, AHEAD)
    before = near & (route.cum <= s0)
    canvas.lines([np.concatenate((view.px(route.xy[before]), shown[:1]))], ZOOM_ROUTE_W, DRIVEN)
    canvas.disc(*point, 15., ORANGE, WHITE, 3.)

    f = font()
    badge_w = max(f.width(t, BADGE_SIZE) for t in BADGE_TEXTS) + 44.
    under = spaced(shown, 10.)
    under = under[under[:, 1] < 14 + BADGE_H + 20]       # the corner with less of the route under it
    self.badge_left = (under[:, 0] < 14 + badge_w + 20).sum() <= (under[:, 0] > WIDTH - 14 - badge_w - 20).sum()
    left = 14. if self.badge_left else WIDTH - 14. - badge_w
    labels = Labels(canvas, line, HEIGHT)
    labels.taken += [(point[0] - 18., point[1] - 18., point[0] + 18., point[1] + 18.), (left - 4., 10., left + badge_w + 4., 18. + BADGE_H)]
    labels.zoom_roads(named, own_road, point)
    low, high = (route.to_lonlat(c) for c in corners(view))
    seen = set()
    labels.zoom_dongs([(d.name, [view.px(route.to_m(r)) for r in d.rings]) for d in files.dongs(low, high)], seen)
    labels.zoom_places([(rank, name, view.px(route.to_m(at))) for rank, name, at in files.places(low, high)], seen)
    self.driven = Driven(canvas, shown, cum, ZOOM_ROUTE_W, s0)

  def picture(self, s, text):
    canvas = self.driven.upto(s)
    w = font().width(text, BADGE_SIZE) + 44.
    left = 14. if self.badge_left else WIDTH - 14. - w
    canvas.box(left, 14., w, BADGE_H, 14, TAG_GROUND, TAG_ALPHA, ORANGE, 3.)
    canvas.text(left + 22., 14. + BADGE_H / 2. + .37 * BADGE_SIZE, text, BADGE_SIZE, WHITE)
    return framed(canvas)


ROW_H = 74


def info_picture(rows):
  """Rows of (text, its colour, distance), for the turn and the camera ahead."""
  canvas = Canvas(WIDTH, ROW_H * len(rows) + 16, TAG_GROUND)
  for i, (text, color, distance) in enumerate(rows):
    base, w = 8 + ROW_H * (i + .5) + .37 * 46, font().width(distance, 46)
    canvas.text(WIDTH - 26 - w, base, distance, 46, WHITE)
    canvas.text(26, base, font().shorten(text, 46, WIDTH - 82 - w), 46, color)
  return framed(canvas)


def waiting_picture():
  """Guidance is running, the phone sends no route: its setting may be off."""
  text, size = "경로 수신 대기 · TmapNda '경로선 콤마 표시'", 29
  canvas = Canvas(WIDTH, 76, TAG_GROUND)
  text = font().shorten(text, size, WIDTH - 32)
  canvas.text((WIDTH - font().width(text, size)) / 2., 38 + .37 * size, text, size, (220, 220, 220))
  return framed(canvas)

