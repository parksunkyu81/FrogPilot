"""Equinox custom: what the route map is drawn from.

  /dev/shm/route_map.bin        the phone's route, from equinox_route_map.py
  /data/media/0/minimap/        copied there once by hand, made from OpenStreetMap by tools/route_map/ of equinox-custom:
    minimap_kr.idx, .bin          roads with their names and buildings, in tiles of 0.01 degrees
    overview_kr.bin               all of Korea, coarse, under routes too long for the tiles
    places_kr.bin                 cities to neighbourhoods, a point each
    dongs_kr.bin                  the boundaries of 읍, 면, and 동

Whatever is missing or broken is left out of the map. Coordinates: lon, lat in degrees, or x, y in metres east and north of the route's first
corner."""
import os
import struct
import zlib

from types import SimpleNamespace

import numpy as np

ROUTE_FILE = os.getenv("ROUTE_MAP_FILE", "/dev/shm/route_map.bin")
MAP_FOLDER = os.getenv("EQUINOX_MAP_FOLDER", "/data/media/0/minimap")

TILE = .01
M_PER_DEG = 111320.
LAND, BORDERS, MOTORWAY, TRUNK, PRIMARY = range(5)     # overview_kr.bin
NAMED_CLASS_MAX = 4                                    # of the OSM road classes 0 motorway .. 6 service


class Route:
  def __init__(self, version, lat0, lon0, kx, length, xy, cum):
    self.version, self.lat0, self.lon0, self.kx, self.length, self.xy, self.cum = version, lat0, lon0, kx, length, xy, cum

  def to_m(self, lonlat):
    return (np.asarray(lonlat, np.float64) - (self.lon0, self.lat0)) * (self.kx, M_PER_DEG)

  def to_lonlat(self, xy):
    return np.asarray(xy, np.float64) / (self.kx, M_PER_DEG) + (self.lon0, self.lat0)

  def at(self, s):
    """The point s metres along."""
    return np.array([np.interp(s, self.cum, self.xy[:, 0]), np.interp(s, self.cum, self.xy[:, 1])])


def load_route(path=None):
  with open(path or ROUTE_FILE, "rb") as f:
    data = f.read()
  magic, version, n, lat0, lon0, kx, length = struct.unpack_from("<4sIIddff", data)
  start = struct.calcsize("<4sIIddff")
  if magic != b"RMAP" or n < 2 or kx <= 0. or len(data) < start + 12 * n:
    raise ValueError("no route")
  numbers = np.frombuffer(data, "<f4", 3 * n, start).astype(np.float64)
  return Route(version, lat0, lon0, kx, length, numbers[:2 * n].reshape(n, 2), numbers[2 * n:])


def _points(data, at, tx, ty):
  """One list of a tile, each point as the steps from the one before. Returns (lon, lat) and where it ends."""
  n = data[at] | data[at + 1] << 8
  steps = np.frombuffer(data, "<i2", 2 * n, at + 2).reshape(n, 2).astype(np.int64)
  return (np.cumsum(steps, 0) & 0xffff) / 65535. * TILE + (tx * TILE, ty * TILE), at + 2 + 4 * n


class MapFiles:
  def __init__(self, folder=None):
    self.folder = folder or MAP_FOLDER
    self._kept = {}

  def _once(self, name, read):
    """Read once. A file that is not there yet is looked for again with the next picture."""
    if name not in self._kept:
      try:
        with open(os.path.join(self.folder, name), "rb") as f:
          self._kept[name] = read(f.read())
      except (OSError, ValueError, IndexError, struct.error):
        return None
    return self._kept[name]

  @staticmethod
  def _read_index(data):
    return np.frombuffer(data, np.dtype([("tx", "<i2"), ("ty", "<i2"), ("at", "<u4"), ("roads", "<u4"), ("buildings", "<u4")]))

  def tiles(self, low, high, max_class, buildings):
    """(roads, areas) between the two corners: roads as (class, name or "", points), areas as points."""
    index = self._once("minimap_kr.idx", self._read_index)
    if index is None:
      return [], []
    (x0, y0), (x1, y1) = (np.floor(np.asarray(c) / TILE).astype(int) for c in (low, high))
    tx, ty = index["tx"].astype(int) + 12000, index["ty"].astype(int) + 3000
    roads, areas = [], []
    try:
      with open(os.path.join(self.folder, "minimap_kr.bin"), "rb") as f:
        for i in np.flatnonzero((tx >= x0) & (tx <= x1) & (ty >= y0) & (ty <= y1)):
          f.seek(int(index["at"][i]))
          packed = f.read(int(index["roads"][i]))
          packed_areas = f.read(int(index["buildings"][i])) if buildings else b""
          try:
            self._read_roads(zlib.decompress(packed), int(tx[i]), int(ty[i]), max_class, roads)
            if packed_areas:
              data, at = zlib.decompress(packed_areas), 4
              for _ in range(struct.unpack_from("<I", data)[0]):
                points, at = _points(data, at, int(tx[i]), int(ty[i]))
                areas.append(points)
          except (zlib.error, struct.error, ValueError, IndexError):       # a broken tile
            continue
    except OSError:
      pass
    return roads, areas

  @staticmethod
  def _read_roads(data, tx, ty, max_class, roads):
    names_size, n = struct.unpack_from("<II", data)
    at = 8 + names_size
    names = data[8:at].split(b"\n")
    for _ in range(n):
      kind, name = min(data[at], 6), data[at + 1] | data[at + 2] << 8
      at += 3
      name = names[name].decode("utf-8", "replace") if kind <= NAMED_CLASS_MAX and name < len(names) else ""
      if kind > max_class and not name:
        at += 2 + 4 * (data[at] | data[at + 1] << 8)
        continue
      points, at = _points(data, at, tx, ty)
      if len(points) > 1:
        roads.append((kind, name, points))

  @staticmethod
  def _read_overview(data):
    if data[:4] != b"OVW1":
      raise ValueError
    kinds, at = [[] for _ in range(5)], 8
    for _ in range(struct.unpack_from("<I", data, 4)[0]):
      kind, n = struct.unpack_from("<BI", data, at)
      at += 5
      for _ in range(n):
        size = struct.unpack_from("<I", data, at)[0]
        points = np.frombuffer(data, "<f4", 2 * size, at + 4).reshape(size, 2).astype(np.float64)
        at += 4 + 8 * size
        if kind < 5 and size > 1:
          kinds[kind].append((points.min(0), points.max(0), points))
    return kinds

  def overview(self, kind, low, high):
    kinds = self._once("overview_kr.bin", self._read_overview)
    return [points for a, b, points in kinds[kind] if (b >= low).all() and (a <= high).all()] if kinds else []

  @staticmethod
  def _read_places(data):
    if data[:4] != b"PLC1":
      raise ValueError
    lonlat, ranks, names, at = [], [], [], 8
    for _ in range(struct.unpack_from("<I", data, 4)[0]):
      lon, lat, rank, size = struct.unpack_from("<ffBB", data, at)
      lonlat.append((lon, lat))
      ranks.append(rank)
      names.append(data[at + 10:at + 10 + size])
      at += 10 + size
    return np.array(lonlat, np.float64).reshape(-1, 2), ranks, names

  def places(self, low, high):
    """(rank, name, lonlat): 0 city, 1 borough, 2 town, 3 suburb, 4 quarter, 5 village, 6 neighbourhood."""
    places = self._once("places_kr.bin", self._read_places)
    if places is None:
      return []
    lonlat, ranks, names = places
    return [(ranks[i], names[i].decode("utf-8", "replace"), lonlat[i]) for i in np.flatnonzero(((lonlat >= low) & (lonlat <= high)).all(1))]

  @staticmethod
  def _read_dongs(data):
    if data[:4] != b"DNG1":
      raise ValueError
    out, at = [], 8
    for _ in range(struct.unpack_from("<I", data, 4)[0]):
      size = data[at + 1]
      name = data[at + 2:at + 2 + size]
      at += 2 + size
      *bounds, n = struct.unpack_from("<4fH", data, at)
      at += 18
      rings = []
      for _ in range(n):
        points = struct.unpack_from("<I", data, at)[0]
        rings.append((at + 4, points))
        at += 4 + 8 * points
      out.append((np.array(bounds[:2]), np.array(bounds[2:]), name, rings))
    return data, out

  def dongs(self, low, high):
    """(name, rings in lonlat) of those that may be between the two corners."""
    kept = self._once("dongs_kr.bin", self._read_dongs)
    if kept is None:
      return []
    data, dongs = kept
    return [SimpleNamespace(name=name.decode("utf-8", "replace"),
                            rings=[np.frombuffer(data, "<f4", 2 * n, at).reshape(n, 2).astype(np.float64) for at, n in rings])
            for a, b, name, rings in dongs if (b >= low).all() and (a <= high).all()]

  def dong_at(self, lonlat):
    for dong in self.dongs(lonlat, lonlat):
      if inside(dong.rings, [lonlat])[0]:
        return dong.name
    return ""


def inside(rings, points):
  """Which of the points the area with these rings (and holes) holds."""
  points = np.asarray(points, np.float64)
  out = np.zeros(len(points), bool)
  for ring in rings:
    a, b = ring, np.roll(ring, 1, 0)
    for i in range(0, len(points), 256):
      x, y = points[i:i + 256, :1], points[i:i + 256, 1:]
      crosses = (a[:, 1] > y) != (b[:, 1] > y)
      with np.errstate(divide="ignore", invalid="ignore"):
        left = x < (b[:, 0] - a[:, 0]) * (y - a[:, 1]) / (b[:, 1] - a[:, 1]) + a[:, 0]
      out[i:i + 256] ^= (crosses & left).sum(1) % 2 == 1
  return out
