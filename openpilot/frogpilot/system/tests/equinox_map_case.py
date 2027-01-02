"""Equinox custom: a small made-up town for the tests of the route map, in the formats of the map files."""
import struct
import zlib

import numpy as np

from openpilot.frogpilot.system.equinox_map_files import M_PER_DEG, TILE

LAT0, LON0 = 37.305, 126.805
KX = M_PER_DEG * np.cos(np.radians(LAT0))


def lonlat(points):
  """From metres east and north of LON0, LAT0."""
  return np.asarray(points, float) / (KX, M_PER_DEG) + (LON0, LAT0)


def encode(points, tx, ty):
  q = np.round((points / TILE - (tx, ty)) * 65535.).astype(np.int64)
  steps = np.diff(q, axis=0, prepend=[[0, 0]])
  return struct.pack("<H", len(points)) + ((steps + 32768) % 65536 - 32768).astype("<i2").tobytes()


def pieces(points):
  """A line cut at the tiles' edges: (tile, its part)."""
  dense = np.concatenate([np.linspace(a, b, 30) for a, b in zip(points, points[1:], strict=False)])
  tiles = np.floor(dense / TILE).astype(int)
  cuts = np.flatnonzero((np.diff(tiles, axis=0) != 0).any(1)) + 1
  for part in np.split(np.arange(len(dense)), cuts):
    if len(part) > 1:
      yield tuple(tiles[part[0]]), dense[part]


def write_maps(folder, roads, buildings, places, dongs, overview):
  """Positions in metres. roads: (class, name, line), buildings: outlines, places: (rank, name, point), dongs: (name, rings),
  overview: (kind, lines)."""
  tiles = {}
  for kind, name, line in roads:
    for tile, part in pieces(lonlat(line)):
      tiles.setdefault(tile, ([], []))[0].append((kind, name, part))
  for outline in buildings:
    outline = lonlat(outline)
    tiles.setdefault(tuple(np.floor(outline[0] / TILE).astype(int)), ([], []))[1].append(outline)
  index, data = b"", b""
  for (tx, ty), (lines, outlines) in tiles.items():
    names = sorted({name for _, name, _ in lines} | {""})
    text = "\n".join(names).encode()
    packed = zlib.compress(struct.pack("<II", len(text), len(lines)) + text +
                           b"".join(struct.pack("<BH", kind, names.index(name)) + encode(p, tx, ty) for kind, name, p in lines))
    packed_areas = zlib.compress(struct.pack("<I", len(outlines)) + b"".join(encode(p, tx, ty) for p in outlines))
    index += struct.pack("<hhIII", tx - 12000, ty - 3000, len(data), len(packed), len(packed_areas))
    data += packed + packed_areas
  (folder / "minimap_kr.idx").write_bytes(index)
  (folder / "minimap_kr.bin").write_bytes(data)
  (folder / "places_kr.bin").write_bytes(b"PLC1" + struct.pack("<I", len(places)) + b"".join(
    struct.pack("<ffBB", *lonlat(at), rank, len(name.encode())) + name.encode() for rank, name, at in places))
  rings = [(name, [lonlat(r) for r in rs]) for name, rs in dongs]
  (folder / "dongs_kr.bin").write_bytes(b"DNG1" + struct.pack("<I", len(rings)) + b"".join(
    struct.pack("<BB", 0, len(name.encode())) + name.encode() + struct.pack("<4fH", *np.concatenate(rs).min(0), *np.concatenate(rs).max(0), len(rs)) +
    b"".join(struct.pack("<I", len(r)) + r.astype("<f4").tobytes() for r in rs) for name, rs in rings))
  (folder / "overview_kr.bin").write_bytes(b"OVW1" + struct.pack("<I", len(overview)) + b"".join(
    struct.pack("<BI", kind, len(lines)) + b"".join(struct.pack("<I", len(p)) + lonlat(p).astype("<f4").tobytes() for p in lines)
    for kind, lines in overview))


def write_route(path, points, version=1):
  xy = np.asarray(points, float)
  cum = np.concatenate(([0.], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))))
  path.write_bytes(struct.pack("<4sIIddff", b"RMAP", version, len(xy), LAT0, LON0, KX, cum[-1]) + xy.astype("<f4").tobytes() + cum.astype("<f4").tobytes())
  return float(cum[-1])


def square(x, y, size):
  return [(x, y), (x + size, y), (x + size, y + size), (x, y + size)]


ROUTE = [(0., 0.), (0., 1500.), (900., 1500.), (900., 3000.), (2500., 3100.), (2500., 5000.)]


def town(folder):
  """A town of 4 km with streets every 300 m. Returns the route's length."""
  streets = [(5, "", [(x, -500.), (x, 5500.)]) for x in range(-1500, 4200, 300)] + [(5, "", [(-1500., y), (4200., y)]) for y in range(-500, 5600, 300)]
  roads = [*streets, (1, "중앙대로", [(900., -500.), (900., 5500.)]), (2, "시청로", [(-1500., 1500.), (4200., 1500.)]),
           (3, "강변로", [(-1500., 3000.), (900., 3000.), (4200., 3200.)]), (0, "서해안고속도로", [(-1500., 4200.), (4200., 4400.)])]
  buildings = [square(x + 60., y + 60., 120.) for x in range(-1500, 4200, 300) for y in range(-500, 5500, 300)]
  places = [(0, "가상시", (1500., 2200.)), (4, "역삼동", (200., 900.)), (4, "서쪽마을", (-700., 2500.)), (5, "강변마을", (2100., 3500.))]
  dongs = [("역삼1동", [square(-1500., -500., 2400.)]), ("강변동", [square(900., 1900., 3300.)])]
  write_maps(folder, roads, buildings, places, dongs,
             [(0, [np.array(square(-100000., -100000., 400000.)), np.array(square(0., 150000., 30000.))]), (1, [[(-100000., 100000.), (300000., 120000.)]]),
              (2, [[(0., 0.), (100000., 200000.)]])])
  return write_route(folder / "route_map.bin", ROUTE)
