"""Equinox custom: lines, areas and Korean text drawn into numpy pictures, for the route map (equinox_map_picture.py).

Only numpy: raylib draws with the graphics chip in the process of the screen, and the map is made in another one so that it cannot hold up the
screen. Everything is drawn SS times as large without smoothing and brought down, which smooths the edges.
"""
import functools
import struct

import numpy as np

SS = 3


class Canvas:
  def __init__(self, width, height, color=(0, 0, 0)):
    self.w, self.h = width, height
    self.rgb = np.empty((height, width, 3), np.float32)
    self.rgb[:] = color

  def paint(self, coverage, color, alpha=255):
    a = coverage[..., None] * (alpha / 255.)
    self.rgb += (np.asarray(color, np.float32) - self.rgb) * a

  def paint_at(self, coverage, x, y, color, alpha=255):
    """A smaller picture's coverage with its top left corner at x, y; what lies outside is left out."""
    h, w = coverage.shape
    x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, self.w), min(y + h, self.h)
    if x0 < x1 and y0 < y1:
      part = self.rgb[y0:y1, x0:x1]
      part += (np.asarray(color, np.float32) - part) * (coverage[y0 - y:y1 - y, x0 - x:x1 - x, None] * (alpha / 255.))

  def lines(self, polylines, width, color, alpha=255):
    """Only as much of the picture is worked on as the lines reach."""
    polylines = [np.asarray(p, np.float64) for p in polylines if len(p) > 1]
    if not polylines:
      return
    margin = width / 2. + 2.
    low = np.clip(np.floor(np.min([p.min(0) for p in polylines], 0) - margin), 0, (self.w, self.h)).astype(int)
    high = np.clip(np.ceil(np.max([p.max(0) for p in polylines], 0) + margin), 0, (self.w, self.h)).astype(int)
    if (high > low).all():
      self.paint_at(stroke([p - low for p in polylines], width, *(high - low).tolist()), int(low[0]), int(low[1]), color, alpha)

  def areas(self, polygons, color, alpha=255):
    if len(polygons):
      self.paint(fill(polygons, self.w, self.h), color, alpha)

  def disc(self, x, y, radius, color, edge=None, edge_width=0.):
    """The edge's line runs along the radius, half of it outside."""
    d = np.hypot(np.arange(self.w) - x, np.arange(self.h)[:, None] - y)
    if edge is not None:
      self.paint(np.clip(radius + edge_width / 2. + .5 - d, 0., 1.), edge)
      radius -= edge_width / 2.
    self.paint(np.clip(radius + .5 - d, 0., 1.), color)

  def box(self, x, y, w, h, radius, color, alpha=255, edge=None, edge_width=0., edge_alpha=255):
    if edge is not None:
      outer, inner = (rounded(self.w, self.h, x - k, y - k, w + 2 * k, h + 2 * k, radius + k) for k in (edge_width / 2., -edge_width / 2.))
      self.paint(inner, color, alpha)
      self.paint(outer - inner, edge, edge_alpha)
    else:
      self.paint(rounded(self.w, self.h, x, y, w, h, radius), color, alpha)

  def text(self, x, baseline, string, size, color, outline=None, outline_width=0.):
    """x: the left end."""
    for line_width, c in (((outline_width, outline),) if outline is not None else ()) + ((0., color),):
      at = x
      for char in string:
        glyph, advance = font().glyph(char, size, line_width)
        if glyph is not None:
          coverage, left, top = glyph
          self.paint_at(coverage, round(at) + left, round(baseline) + top, c)
        at += advance


def rounded(width, height, x, y, w, h, radius):
  """Coverage of a box with round corners."""
  px = np.abs(np.arange(width) + .5 - (x + w / 2.)) - (w / 2. - radius)
  py = np.abs(np.arange(height)[:, None] + .5 - (y + h / 2.)) - (h / 2. - radius)
  return np.clip(.5 - (np.hypot(np.maximum(px, 0.), np.maximum(py, 0.)) + np.minimum(np.maximum(px, py), 0.) - radius), 0., 1.)


def _smooth(big, width, height):
  return big.reshape(height, SS, width, SS).mean((1, 3), dtype=np.float32)


def _segments(polylines, closed=False):
  points = np.concatenate(polylines)
  ends = np.cumsum([len(p) for p in polylines])
  if closed:
    following = np.arange(1, len(points) + 1)
    following[ends - 1] = np.concatenate(([0], ends[:-1]))
    return points, points[following]
  keep = np.ones(len(points), bool)
  keep[ends - 1] = False
  start = np.flatnonzero(keep)
  return points[start], points[start + 1]


def stroke(polylines, width, w, h):
  """Coverage of lines of this width with round ends and corners. polylines: arrays of (x, y)."""
  W, H, r = w * SS, h * SS, max(width * SS / 2., .5)
  a, b = _segments([np.asarray(p, np.float64) for p in polylines])
  a, b = a * SS, b * SS
  reach = r + 1.
  near = (np.maximum(a, b) >= -reach).all(1) & (np.minimum(a, b) <= (W + reach, H + reach)).all(1)
  a, b = a[near], b[near]
  if not len(a):
    return np.zeros((h, w), np.float32)
  # only the part of a long segment that is in the picture
  d = b - a
  with np.errstate(divide="ignore", invalid="ignore"):
    t = np.stack([(np.array((-reach, -reach)) - a) / d, (np.array((W + reach, H + reach)) - a) / d])
  t = np.where(d == 0., np.array((-np.inf, np.inf))[:, None, None], t)
  t0, t1 = np.clip(t.min(0).max(1), 0., 1.), np.clip(t.max(0).min(1), 0., 1.)
  seen = t0 <= t1
  a, d, t0, t1 = a[seen], d[seen], t0[seen], t1[seen]
  a, d = a + d * t0[:, None], d * (t1 - t0)[:, None]

  n = np.ceil(np.hypot(d[:, 0], d[:, 1])).astype(np.int64) + 1
  first = np.repeat(np.cumsum(n) - n, n)
  along = (np.arange(len(first)) - first) / np.maximum(np.repeat(n, n) - 1, 1)
  at = np.repeat(a, n, 0) + np.repeat(d, n, 0) * along[:, None]
  # every pixel the line's middle runs through once, with a margin around the picture, then a disc at each
  m = int(reach) + 2
  x, y = np.floor(at[:, 0]).astype(np.int64) + m, np.floor(at[:, 1]).astype(np.int64) + m
  inside = (x >= 0) & (x < W + 2 * m) & (y >= 0) & (y < H + 2 * m)
  middle = np.unique(y[inside] * (W + 2 * m) + x[inside])
  y, x = middle // (W + 2 * m) - m, middle % (W + 2 * m) - m
  starts, stops = [], []
  for dy in range(-int(r), int(r) + 1):
    half = int(round((r * r - dy * dy) ** .5 - .5))
    row = y + dy
    ok = (row >= 0) & (row < H) & (x + half >= 0) & (x - half < W)
    base = row[ok] * (W + 1)
    starts.append(base + np.maximum(x[ok] - half, 0))
    stops.append(base + np.minimum(x[ok] + half + 1, W))
  change = np.bincount(np.concatenate(starts), minlength=H * (W + 1)) - np.bincount(np.concatenate(stops), minlength=H * (W + 1))
  return _smooth(np.cumsum(change.reshape(H, W + 1), 1)[:, :W] > 0, w, h)


def fill(polygons, w, h, winding=False):
  """Coverage of closed areas. What an even number of them covers is left out, or with winding, what they go around as often either way."""
  W, H = w * SS, h * SS
  a, b = _segments([np.asarray(p, np.float64) * SS for p in polygons], closed=True)
  sign = np.where(a[:, 1] < b[:, 1], 1, -1)
  low, high = np.where((sign > 0)[:, None], a, b), np.where((sign > 0)[:, None], b, a)
  # the rows whose middle the edge crosses
  top = np.clip(np.ceil(low[:, 1] - .5), 0, H).astype(np.int64)
  n = np.clip(np.ceil(high[:, 1] - .5), 0, H).astype(np.int64) - top
  n = np.maximum(n, 0)
  if not n.sum():
    return np.zeros((h, w), np.float32)
  first = np.repeat(np.cumsum(n) - n, n)
  row = np.repeat(top, n) + np.arange(len(first)) - first
  slope = np.repeat((high[:, 0] - low[:, 0]) / np.maximum(high[:, 1] - low[:, 1], 1e-9), n)
  x = np.repeat(low[:, 0], n) + (row + .5 - np.repeat(low[:, 1], n)) * slope
  at = row * (W + 1) + np.clip(np.ceil(x - .5), 0, W).astype(np.int64)
  change = np.bincount(at, np.repeat(sign, n) if winding else None, H * (W + 1)).astype(np.int64)
  inside = np.cumsum(change.reshape(H, W + 1), 1)[:, :W]
  return _smooth(inside != 0 if winding else inside % 2 == 1, w, h)


# *** text ***

FONT = "openpilot/frogpilot/selfdrive/assets/fonts/NotoSansKR-Bold.otf"


@functools.cache
def font():
  import os

  from openpilot.common.basedir import BASEDIR
  with open(os.path.join(BASEDIR, FONT), "rb") as f:
    return Font(f.read())


def _index(data, at):
  """A CFF index: its entries' (start, end), and where it ends."""
  count = struct.unpack_from(">H", data, at)[0]
  if count == 0:
    return [], at + 2
  size = data[at + 2]
  offsets = [int.from_bytes(data[at + 3 + i * size:at + 3 + (i + 1) * size], "big") for i in range(count + 1)]
  base = at + 2 + (count + 1) * size
  return [(base + a, base + b) for a, b in zip(offsets, offsets[1:], strict=False)], base + offsets[-1]


def _dict(data):
  """A CFF dictionary of whole numbers (the others are not needed)."""
  out, numbers, i = {}, [], 0
  while i < len(data):
    b = data[i]
    i += 1
    if b <= 21:
      if b == 12:
        b = 1200 + data[i]
        i += 1
      out[b], numbers = numbers, []
    elif b == 28:
      numbers.append(struct.unpack_from(">h", data, i)[0])
      i += 2
    elif b == 29:
      numbers.append(struct.unpack_from(">i", data, i)[0])
      i += 4
    elif b == 30:
      while data[i] & 15 != 15 and data[i] >> 4 != 15:
        i += 1
      i += 1
      numbers.append(0)
    elif b <= 246:
      numbers.append(b - 139)
    elif b <= 250:
      numbers.append((b - 247) * 256 + data[i] + 108)
      i += 1
    else:
      numbers.append(-(b - 251) * 256 - data[i] - 108)
      i += 1
  return out


class Font:
  """An OpenType font with CFF outlines: enough of it for the letters of a name."""

  def __init__(self, data):
    self.data = data
    tables = {data[12 + 16 * i:16 + 16 * i]: struct.unpack_from(">II", data, 20 + 16 * i) for i in range(struct.unpack_from(">H", data, 4)[0])}
    self.em = struct.unpack_from(">H", data, tables[b"head"][0] + 18)[0]
    hhea = tables[b"hhea"][0]
    self.ascent, self.descent = (v / self.em for v in struct.unpack_from(">hh", data, hhea + 4))
    self.hmtx, self.long_metrics = tables[b"hmtx"][0], struct.unpack_from(">H", data, hhea + 34)[0]
    self.chars = self._chars(tables[b"cmap"][0])

    cff = tables[b"CFF "][0]
    _, at = _index(data, cff + data[cff + 2])
    top, at = _index(data, at)
    _, at = _index(data, at)
    self.global_subrs, _ = _index(data, at)
    top = _dict(data[top[0][0]:top[0][1]])
    self.glyphs, _ = _index(data, cff + top[17][0])
    self.select = None
    self.subrs = [self._subrs(cff, top)]
    if 1236 in top:            # one font for each script
      self.subrs = [self._subrs(cff, _dict(data[a:b])) for a, b in _index(data, cff + top[1236][0])[0]]
      self.select = self._select(cff + top[1237][0])
    self._cache = {}

  def _subrs(self, cff, entries):
    if 18 not in entries:
      return []
    size, at = entries[18]
    private = _dict(self.data[cff + at:cff + at + size])
    return _index(self.data, cff + at + private[19][0])[0] if 19 in private else []

  def _select(self, at):
    data = self.data
    if data[at] == 0:
      return list(data[at + 1:at + 1 + len(self.glyphs)])
    n = struct.unpack_from(">H", data, at + 1)[0]
    out = []
    for i in range(n):
      first, which, following = struct.unpack_from(">HBH", data, at + 3 + 3 * i)
      out += [which] * (following - first)
    return out

  def _chars(self, cmap):
    data, chars = self.data, {}
    for i in range(struct.unpack_from(">H", data, cmap + 2)[0]):
      at = cmap + struct.unpack_from(">I", data, cmap + 8 + 8 * i)[0]
      if struct.unpack_from(">H", data, at)[0] == 12:
        for k in range(struct.unpack_from(">I", data, at + 12)[0]):
          first, last, glyph = struct.unpack_from(">III", data, at + 16 + 12 * k)
          chars.update(zip(range(first, last + 1), range(glyph, glyph + last - first + 1), strict=True))
    return chars

  def advance(self, char, size):
    i = min(self.chars.get(ord(char), 0), self.long_metrics - 1)
    return struct.unpack_from(">H", self.data, self.hmtx + 4 * i)[0] * size / self.em

  def width(self, string, size):
    return sum(self.advance(c, size) for c in string)

  def shorten(self, string, size, width):
    if self.width(string, size) <= width:
      return string
    while string and self.width(string + "…", size) > width:
      string = string[:-1]
    return string + "…"

  def glyph(self, char, size, line_width=0.):
    """((coverage, its left, its top), advance); line_width: the outline alone, this thick."""
    key = char, size, line_width
    if key not in self._cache:
      if len(self._cache) > 2000:
        self._cache.clear()
      self._cache[key] = self._draw(char, size, line_width), self.advance(char, size)
    return self._cache[key]

  def _draw(self, char, size, line_width):
    contours = [np.array(c) * (size / self.em, -size / self.em) for c in self.outline(self.chars.get(ord(char), 0)) if len(c) > 1]
    if not contours:
      return None
    points = np.concatenate(contours)
    margin = line_width / 2. + 1.
    left, top = np.floor(points.min(0) - margin).astype(int)
    right, bottom = np.ceil(points.max(0) + margin).astype(int)
    contours = [c - (left, top) for c in contours]
    w, h = right - left, bottom - top
    coverage = stroke([np.concatenate((c, c[:1])) for c in contours], line_width, w, h) if line_width > 0. else fill(contours, w, h, winding=True)
    return coverage, int(left), int(top)

  def outline(self, glyph):
    """The contours of a glyph as lists of (x, y), curves cut into short lines (Adobe Technical Note 5177)."""
    data, global_subrs = self.data, self.global_subrs
    subrs = self.subrs[self.select[glyph] if self.select else 0]
    contours, stack = [], []
    x = y = 0.
    hints = 0

    def bias(index):
      return 107 if len(index) < 1240 else 1131 if len(index) < 33900 else 32768

    def move(dx, dy):
      nonlocal x, y
      x, y = x + dx, y + dy
      contours.append([(x, y)])

    def line(dx, dy):
      nonlocal x, y
      x, y = x + dx, y + dy
      contours[-1].append((x, y))

    def curve(ax, ay, bx, by, cx, cy):
      nonlocal x, y
      x0, y0 = x, y
      x1, y1 = x0 + ax, y0 + ay
      x2, y2 = x1 + bx, y1 + by
      x, y = x2 + cx, y2 + cy
      for t in (.2, .4, .6, .8, 1.):
        u = 1. - t
        p, q, r, s = u * u * u, 3. * u * u * t, 3. * u * t * t, t * t * t
        contours[-1].append((p * x0 + q * x1 + r * x2 + s * x, p * y0 + q * y1 + r * y2 + s * y))

    def run(at, end):
      nonlocal hints
      while at < end:
        b = data[at]
        at += 1
        if b >= 32 or b == 28:
          if b == 28:
            stack.append(struct.unpack_from(">h", data, at)[0])
            at += 2
          elif b <= 246:
            stack.append(b - 139)
          elif b <= 250:
            stack.append((b - 247) * 256 + data[at] + 108)
            at += 1
          elif b <= 254:
            stack.append(-(b - 251) * 256 - data[at] - 108)
            at += 1
          else:
            stack.append(struct.unpack_from(">i", data, at)[0] / 65536.)
            at += 4
          continue
        if b in (10, 29):
          index = subrs if b == 10 else global_subrs
          if run(*index[int(stack.pop()) + bias(index)]):
            return True
          continue
        if b == 11:
          return False
        s = stack
        if b == 14:
          return True
        if b in (1, 3, 18, 23):
          hints += len(s) // 2
        elif b in (19, 20):
          hints += len(s) // 2
          at += (hints + 7) // 8
        elif b == 21:
          move(s[-2], s[-1])
        elif b == 22:
          move(s[-1], 0)
        elif b == 4:
          move(0, s[-1])
        elif b == 5:
          for i in range(0, len(s) - 1, 2):
            line(s[i], s[i + 1])
        elif b in (6, 7):
          for i, d in enumerate(s):
            line(*((d, 0) if (b == 6) == (i % 2 == 0) else (0, d)))
        elif b == 8:
          for i in range(0, len(s) - 5, 6):
            curve(*s[i:i + 6])
        elif b == 24:
          for i in range(0, len(s) - 7, 6):
            curve(*s[i:i + 6])
          line(s[-2], s[-1])
        elif b == 25:
          for i in range(0, len(s) - 7, 2):
            line(s[i], s[i + 1])
          curve(*s[-6:])
        elif b == 26:
          first = s[0] if len(s) % 4 else 0
          for i in range(len(s) % 4, len(s) - 3, 4):
            curve(first, s[i], s[i + 1], s[i + 2], 0, s[i + 3])
            first = 0
        elif b == 27:
          first = s[0] if len(s) % 4 else 0
          for i in range(len(s) % 4, len(s) - 3, 4):
            curve(s[i], first, s[i + 1], s[i + 2], s[i + 3], 0)
            first = 0
        elif b in (30, 31):
          flat = b == 31
          for i in range(0, len(s) - 3, 4):
            last = s[i + 4] if len(s) - i == 5 else 0
            if flat:
              curve(s[i], 0, s[i + 1], s[i + 2], last, s[i + 3])
            else:
              curve(0, s[i], s[i + 1], s[i + 2], s[i + 3], last)
            flat = not flat
        elif b == 12:
          b = data[at]
          at += 1
          if b == 34:
            curve(s[0], 0, s[1], s[2], s[3], 0)
            curve(s[4], 0, s[5], -s[2], s[6], 0)
          elif b == 35:
            curve(*s[:6])
            curve(*s[6:12])
          elif b == 36:
            curve(*s[:5], 0)
            curve(s[5], 0, *s[6:8], s[8], -(s[1] + s[3] + s[7]))
          elif b == 37:
            dx, dy = sum(s[:10:2]), sum(s[1:10:2])
            curve(*s[:6])
            curve(*s[6:10], *((s[10], -dy) if abs(dx) > abs(dy) else (-dx, s[10])))
        stack.clear()
      return False

    run(*self.glyphs[glyph])
    return contours
