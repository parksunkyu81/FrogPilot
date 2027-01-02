"""Equinox custom: small pictures with a clear ground for the driving screen, made with numpy (equinox_map_draw.py) and kept until they change.

raylib draws on the CPU in 1.0. So text, signs and boxes are painted once into a picture of their own, and every frame only puts the pictures up.
A picture takes the coordinates of the whole screen in equinox-custom's pixels (1040 high) and holds the part of it that it covers.
"""
import functools
import math
import struct
import zlib

import numpy as np

from openpilot.frogpilot.system.equinox_map_draw import fill, font, rounded, stroke


def coverage_ring(w, h, x, y, radius):
  return np.clip(radius + .5 - np.hypot(np.arange(w) + .5 - x, np.arange(h)[:, None] + .5 - y), 0., 1.).astype(np.float32)


class Picture:
  """x, y, w, h: what it covers. Colours are (r, g, b) or (r, g, b, alpha)."""

  def __init__(self, x, y, w, h, scale=1.):
    self.scale = scale
    self.left, self.top = math.floor(x * scale), math.floor(y * scale)            # in the screen's pixels
    self.w, self.h = math.ceil((x + w) * scale) - self.left, math.ceil((y + h) * scale) - self.top
    self.px = np.zeros((self.h, self.w, 4), np.float32)                           # colours already multiplied by alpha
    self.clip = None

  def _xy(self, points):
    return np.asarray(points, np.float64) * self.scale - (self.left, self.top)

  def _put(self, coverage, x, y, color):
    """coverage's top left corner at pixel x, y. color: one, or one for each row."""
    h, w = coverage.shape
    x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, self.w), min(y + h, self.h)
    if x0 >= x1 or y0 >= y1:
      return
    a = coverage[y0 - y:y1 - y, x0 - x:x1 - x, None]
    if self.clip is not None:
      a = a * self.clip[y0:y1, x0:x1, None]
    color = np.asarray(color, np.float32)
    if color.ndim == 2:
      color = color[y0 - y:y1 - y, None]
    if color.shape[-1] == 3:
      color = np.concatenate((color, np.full(color.shape[:-1] + (1,), 255., np.float32)), -1)
    a = a * (color[..., 3:] / 255.)
    part = self.px[y0:y1, x0:x1]
    part *= 1. - a
    part += a * np.concatenate((color[..., :3], np.full(color.shape[:-1] + (1,), 255., np.float32)), -1)

  def _area(self, points, margin):
    """The part of the picture that points reach, and the points in it."""
    points = [self._xy(p) for p in points]
    low = np.floor(np.min([p.min(0) for p in points], 0) - margin).astype(int)
    high = np.ceil(np.max([p.max(0) for p in points], 0) + margin).astype(int)
    low, high = np.maximum(low, 0), np.minimum(high, (self.w, self.h))
    return (low, high - low, [p - low for p in points]) if (high > low).all() else None

  def box(self, x, y, w, h, radius, color, edge=None, edge_width=0.):
    """The edge's line runs along the outline, half of it outside. color None: the edge alone. Two colours: from top to bottom."""
    k = edge_width / 2. if edge is not None else 0.
    px, py = self._xy((x, y)) - k * self.scale
    pw, ph, k, r = (w + 2 * k) * self.scale, (h + 2 * k) * self.scale, k * self.scale, radius * self.scale
    left, top = math.floor(px), math.floor(py)
    size = math.ceil(px + pw) - left, math.ceil(py + ph) - top
    outer = rounded(*size, px - left, py - top, pw, ph, r + k)
    inner = outer if edge is None else rounded(*size, px - left + 2 * k, py - top + 2 * k, pw - 4 * k, ph - 4 * k, max(r - k, 0.))
    if color is not None:
      if np.ndim(color) == 2:
        t = np.linspace(0., 1., size[1])[:, None]
        color = np.asarray(color[0], np.float32) * (1. - t) + np.asarray(color[1], np.float32) * t
      self._put(inner, left, top, color)
    if edge is not None:
      self._put(outer - inner, left, top, edge)

  def rect(self, x, y, w, h, color):
    self.box(x, y, w, h, 0., color)

  def clip_box(self, x, y, w, h, radius=0.):
    """What is painted next stays inside."""
    px, py = self._xy((x, y))
    self.clip = rounded(self.w, self.h, px, py, w * self.scale, h * self.scale, radius * self.scale)

  def clip_off(self):
    self.clip = None

  def polygon(self, points, color):
    """color: one, or two from top to bottom."""
    area = self._area([points], 1.)
    if area is None:
      return
    low, size, points = area
    if np.ndim(color) == 2:
      t = np.linspace(0., 1., size[1])[:, None]
      color = np.asarray(color[0], np.float32) * (1. - t) + np.asarray(color[1], np.float32) * t
    self._put(fill(points, *size.tolist()), *low.tolist(), color)

  def polygons(self, polygons, color):
    """Many that do not meet, at once."""
    area = self._area(polygons, 1.)
    if area is not None:
      low, size, polygons = area
      self._put(fill(polygons, *size.tolist()), *low.tolist(), color)

  def line(self, points, width, color, closed=False):
    """With round ends and corners."""
    points = list(points) + ([points[0]] if closed else [])
    area = self._area([points], width * self.scale / 2. + 2.)
    if area is not None:
      low, size, points = area
      self._put(stroke(points, width * self.scale, *size.tolist()), *low.tolist(), color)

  def bar(self, a, b, width, color):
    """A straight line with square ends."""
    a, b = np.asarray(a, np.float64), np.asarray(b, np.float64)
    way = (b - a) / max(float(np.hypot(*(b - a))), 1e-9) * width / 2.
    side = np.array((-way[1], way[0]))
    self.polygon((a + side, b + side, b - side, a - side), color)

  def disc(self, x, y, radius, color, edge=None, edge_width=0.):
    """The edge's line runs along the radius, half of it outside."""
    px, py = self._xy((x, y))
    r, k = radius * self.scale, edge_width * self.scale / 2. if edge is not None else 0.
    left, top, n = math.floor(px - r - k) - 1, math.floor(py - r - k) - 1, math.ceil(2 * (r + k)) + 3
    inner = coverage_ring(n, n, px - left, py - top, r - k)
    if color is not None:
      self._put(inner, left, top, color)
    if edge is not None:
      self._put(coverage_ring(n, n, px - left, py - top, r + k) - inner, left, top, edge)

  def text(self, x, baseline, string, size, color, align="l"):
    """x: the left end, the middle (c) or the right end (r)."""
    size = size * self.scale
    at, base = self._xy((x, baseline))
    if align != "l":
      at -= font().width(string, size) * (.5 if align == "c" else 1.)
    for char in string:
      glyph, advance = font().glyph(char, size)
      if glyph is not None:
        coverage, left, top = glyph
        self._put(coverage, round(at) + left, round(base) + top, color)
      at += advance

  def image(self, x, y, pixels):
    """pixels: premultiplied floats in the screen's pixels, its top left corner at x, y."""
    px, py = (round(v) for v in self._xy((x, y)))
    h, w = pixels.shape[:2]
    x0, y0, x1, y1 = max(px, 0), max(py, 0), min(px + w, self.w), min(py + h, self.h)
    if x0 < x1 and y0 < y1:
      source = pixels[y0 - py:y1 - py, x0 - px:x1 - px]
      part = self.px[y0:y1, x0:x1]
      part *= 1. - source[..., 3:] / 255.
      part += source

  def pixels(self):
    """One number for each pixel, as rl.cpu.blit takes them."""
    return np.ascontiguousarray(np.clip(self.px + .5, 0., 255.).astype(np.uint8)).view(np.uint32)[..., 0]


def width(string, size):
  return font().width(string, size)


def shorten(string, size, room):
  return font().shorten(string, size, room)


@functools.lru_cache(maxsize=512)
def fit(string, largest, room, smallest=12):
  """The largest whole size at which the text is no wider."""
  return next((size for size in range(largest, smallest, -1) if width(string, size) <= room), smallest)


DIGIT = .735                      # a digit's or capital's height in the font's size


def middle(y, size):
  """The baseline of digits and capitals whose middle is at y. Hangul sits a little lower and larger, and looks level with it."""
  return y + DIGIT * size / 2.


def load_image(path):
  """A PNG as tools for this screen leave it (RGBA, 8 bit, no filter), as premultiplied floats."""
  with open(path, "rb") as f:
    data = f.read()
  at, packed = 8, b""
  while at < len(data):
    length, kind = struct.unpack_from(">I4s", data, at)
    chunk = data[at + 8:at + 8 + length]
    if kind == b"IHDR":
      w, h, *rest = struct.unpack(">IIBBBBB", chunk)
      if rest != [8, 6, 0, 0, 0]:
        raise ValueError(path)
    elif kind == b"IDAT":
      packed += chunk
    at += length + 12
  rows = np.frombuffer(zlib.decompress(packed), np.uint8).reshape(h, 1 + 4 * w)
  if rows[:, 0].any():
    raise ValueError(path)
  out = rows[:, 1:].reshape(h, w, 4).astype(np.float32)
  out[..., :3] *= out[..., 3:] / 255.
  return out


def turned(pixels, degrees):
  """A square picture turned clockwise around its middle."""
  n = len(pixels)
  c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
  at = np.arange(n) - (n - 1) / 2.
  x = (c * at + s * at[:, None] + (n - 1) / 2.).astype(np.float32)
  y = (-s * at + c * at[:, None] + (n - 1) / 2.).astype(np.float32)
  inside = (x >= 0.) & (x < n - 1) & (y >= 0.) & (y < n - 1)
  x, y = np.where(inside, x, 0.), np.where(inside, y, 0.)
  x0, y0 = x.astype(np.intp), y.astype(np.intp)
  fx, fy = (x - x0)[..., None], (y - y0)[..., None]
  flat, i = pixels.reshape(-1, 4), y0 * n + x0
  top = flat[i] * (1. - fx) + flat[i + 1] * fx
  low = flat[i + n] * (1. - fx) + flat[i + n + 1] * fx
  return (top * (1. - fy) + low * fy) * inside[..., None]


def arc(x, y, radius, start, stop):
  """Points on a circle. Degrees, from the right, clockwise."""
  a = np.radians(np.linspace(start, stop, max(int(abs(stop - start) / 6.) + 1, 2)))
  return np.stack((x + radius * np.cos(a), y + radius * np.sin(a)), 1)


def cubic(p0, p1, p2, p3, n=12):
  t = np.linspace(0., 1., n + 1)[:, None]
  u = 1. - t
  p0, p1, p2, p3 = (np.asarray(p, np.float64) for p in (p0, p1, p2, p3))
  return u ** 3 * p0 + 3. * u * u * t * p1 + 3. * u * t * t * p2 + t ** 3 * p3
