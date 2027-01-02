#!/usr/bin/env python3
"""The map under the driven path, made once from the OpenStreetMap file on this PC. Nothing about a drive leaves the PC.

  python mapdata.py       makes replay_cache/map.sqlite from osm/south-korea-latest.osm.pbf (needs the packages osmium and shapely;
                          the replay itself only reads the result)
"""
import json
import os
import sqlite3
import sys
import time
import zlib

import numpy as np

from config import BASE, CACHE

SOURCE = os.path.join(BASE, "osm", "south-korea-latest.osm.pbf")
OWN = FILE = os.path.join(CACHE, "map.sqlite")
if not os.path.exists(FILE) and os.path.exists(os.path.join(BASE, "replay_cache", "map.sqlite")):
  FILE = os.path.join(BASE, "replay_cache", "map.sqlite")          # the one of the tool in equinox-custom: it is only read
SIZE = (.25, .05)            # [deg] side of a tile: 0 the overview, 1 every road
PLACES_VERSION = 1
UNIT = 1e-5                  # [deg] one step of a coordinate, about 1 m
ROADS = {"motorway": 0, "motorway_link": 0, "trunk": 1, "trunk_link": 1, "primary": 2, "primary_link": 2, "secondary": 3, "secondary_link": 3,
         "tertiary": 4, "tertiary_link": 4, "unclassified": 5, "residential": 5, "living_street": 5, "service": 6}
PLACES = {"city": 0, "town": 1, "borough": 1, "suburb": 2, "quarter": 3, "village": 3, "neighbourhood": 4}


# *** making it ***

def pack(v):
  return zlib.compress(json.dumps(v, ensure_ascii=False, separators=(",", ":")).encode())


class Maker:
  """Collects what belongs to each tile and puts it on disk now and then: the whole country does not fit in memory."""
  FLUSH = 2_000_000            # coordinates held at most

  def __init__(self, db):
    self.db, self.tiles, self.held = db, {}, 0
    db.execute("create table part (level int, x int, y int, data blob)")

  def flush(self):
    self.db.executemany("insert into part values (?, ?, ?, ?)", ((*k, pack(v)) for k, v in self.tiles.items()))
    self.db.commit()
    self.tiles, self.held = {}, 0

  def finish(self):
    self.flush()
    self.db.execute("create index by_tile on part (level, x, y)")
    keys = self.db.execute("select distinct level, x, y from part").fetchall()
    for key in keys:
      whole = {}
      for (data,) in self.db.execute("select data from part where level = ? and x = ? and y = ?", key):
        for kind, items in json.loads(zlib.decompress(data)).items():
          whole.setdefault(kind, []).extend(items)
      self.db.execute("insert into tile values (?, ?, ?, ?)", (*key, pack(whole)))
    self.db.execute("drop table part")
    self.db.commit()
    self.db.execute("vacuum")
    return len(keys)

  def add(self, level, kind, shape, extra):
    import shapely
    size = SIZE[level]
    x0, y0, x1, y1 = shape.bounds
    for i in range(int(x0 // size), int(x1 // size) + 1):
      for j in range(int(y0 // size), int(y1 // size) + 1):
        part = shape if (x0 // size == x1 // size and y0 // size == y1 // size) else shapely.clip_by_rect(shape, i * size, j * size, (i + 1) * size, (j + 1) * size)
        for g in getattr(part, "geoms", [part]):
          if g.is_empty or g.geom_type not in ("LineString", "Polygon", "Point"):
            continue
          rings = [g.exterior, *g.interiors] if g.geom_type == "Polygon" else [g]
          flat = [np.round((np.array(r.coords) - (i * size, j * size)) / UNIT).astype(int).ravel().tolist() for r in rings]
          self.tiles.setdefault((level, i, j), {}).setdefault(kind, []).append([*extra, flat if kind == "area" else flat[0]])
          self.held += sum(map(len, flat))
    if self.held > self.FLUSH:
      self.flush()


def make(source=SOURCE, target=OWN):
  import osmium
  import shapely
  from osmium.filter import KeyFilter
  begin, tmp = time.monotonic(), target + ".tmp"
  if os.path.exists(tmp):
    os.remove(tmp)
  db = sqlite3.connect(tmp)
  db.execute("create table tile (level int, x int, y int, data blob, primary key (level, x, y)) without rowid")
  db.execute("create table district (level int, name text, x0 real, y0 real, x1 real, y1 real, data blob)")
  m, districts = Maker(db), 0
  factory = osmium.geom.WKBFactory()
  keys = ("highway", "natural", "waterway", "leisure", "landuse", "place", "railway", "boundary")
  areas = osmium.FileProcessor(source).with_areas(KeyFilter("natural", "waterway", "leisure", "landuse", "boundary")).with_filter(KeyFilter(*keys))
  count = 0
  for o in areas:
    count += 1
    if count % 200000 == 0:
      print(f"{count} objects  {time.monotonic() - begin:.0f} s", flush=True)
    tags = o.tags
    try:
      if o.is_node():
        kind, name = tags.get("place"), tags.get("name:ko") or tags.get("name")
        if kind in PLACES and name:
          p = shapely.Point(o.location.lon, o.location.lat)
          m.add(1, "place", p, [PLACES[kind], name])
          if PLACES[kind] <= 2:
            m.add(0, "place", p, [PLACES[kind], name])
        elif tags.get("railway") == "station" and name:
          m.add(1, "place", shapely.Point(o.location.lon, o.location.lat), [5, name if name.endswith("역") else name + "역"])
      elif o.is_way():
        road = ROADS.get(tags.get("highway"))
        rail = tags.get("railway") in ("rail", "subway", "light_rail") and tags.get("tunnel") != "yes" and "service" not in tags
        river = tags.get("waterway") in ("river", "stream", "canal")
        if road is None and not rail and not river or len(o.nodes) < 2 or tags.get("area") == "yes":
          continue
        line = shapely.from_wkb(factory.create_linestring(o))
        if road is not None:
          name = tags.get("name:ko") or tags.get("name") or ""
          m.add(1, "road", line.simplify(1.5e-5), [road, name])
          if road <= 3 and not tags.get("highway").endswith("_link"):
            m.add(0, "road", line.simplify(1.5e-4), [road, name])
        else:
          m.add(1, "line", line.simplify(3e-5), [0 if rail else 1])
          if tags.get("waterway") == "river":
            m.add(0, "line", line.simplify(2e-4), [1])
      elif o.is_area():
        if tags.get("boundary") == "administrative" and tags.get("admin_level") in ("4", "6", "7", "8", "10"):
          name = tags.get("name:ko") or tags.get("name")
          if name:
            shape = shapely.from_wkb(factory.create_multipolygon(o)).simplify(1e-4)
            rings = [np.round(np.array(r.coords), 5).tolist() for g in getattr(shape, "geoms", [shape]) for r in (g.exterior, *g.interiors)]
            db.execute("insert into district values (?, ?, ?, ?, ?, ?, ?)", (int(tags.get("admin_level")), name, *shape.bounds, pack(rings)))
            districts += 1
          continue
        water = tags.get("natural") == "water" or tags.get("waterway") == "riverbank"
        green = tags.get("leisure") in ("park", "golf_course", "nature_reserve") or tags.get("landuse") in ("forest", "grass", "cemetery") or tags.get("natural") == "wood"
        if not water and not green:
          continue
        shape = shapely.from_wkb(factory.create_multipolygon(o))
        if shape.area < 2e-8:            # about 200 m²
          continue
        kind = 0 if water else 1
        fine = shape.simplify(3e-5)
        m.add(1, "area", fine if fine.is_valid else fine.buffer(0), [kind])
        if shape.area > 1e-5:            # about 0.1 km²
          rough = shape.simplify(3e-4)
          m.add(0, "area", rough if rough.is_valid else rough.buffer(0), [kind])
    except (RuntimeError, ValueError, shapely.errors.GEOSException):       # a broken outline in the source
      continue
  print(f"read in {time.monotonic() - begin:.0f} s, {districts} districts", flush=True)
  print(m.finish(), "tiles", flush=True)
  db.close()
  os.replace(tmp, target)
  print(f"{os.path.getsize(target) / 1e6:.0f} MB in {time.monotonic() - begin:.0f} s")


# *** reading it ***

def tile(level, x, y):
  """The stored tile as JSON bytes, b"{}" where the map is empty, None without a map file."""
  if not os.path.exists(FILE):
    return None
  db = sqlite3.connect(f"file:{FILE}?mode=ro", uri=True)
  try:
    row = db.execute("select data from tile where level = ? and x = ? and y = ?", (level, x, y)).fetchone()
  finally:
    db.close()
  return zlib.decompress(row[0]) if row else b"{}"


def _inside(rings, x, y):
  """Even-odd rule for many points at once."""
  hit = np.zeros(len(x), bool)
  for r in rings:
    r = np.array(r)
    for (ax, ay), (bx, by) in zip(r[:-1], r[1:], strict=True):
      cross = (ay > y) != (by > y)
      if cross.any():
        hit[cross] ^= x[cross] < (bx - ax) * (y[cross] - ay) / (by - ay) + ax
  return hit


class Ground:
  """Names of the ground under a path: the road and the district at each point."""
  def __init__(self, lat, lon):
    self.lat, self.lon = np.asarray(lat), np.asarray(lon)

  def districts(self):
    """["용인시 수지구 죽전동", ...]"""
    x, y, names = self.lon, self.lat, [{} for _ in self.lat]
    db = sqlite3.connect(f"file:{FILE}?mode=ro", uri=True)
    try:
      rows = db.execute("select level, name, data from district where x0 <= ? and x1 >= ? and y0 <= ? and y1 >= ? order by level",
                        (float(x.max()), float(x.min()), float(y.max()), float(y.min()))).fetchall()
    finally:
      db.close()
    for level, name, data in rows:
      for i in np.flatnonzero(_inside(json.loads(zlib.decompress(data)), x, y)):
        names[i][level] = name
    out = []
    for n in names:
      parts = [n[k] for k in (6, 7, 8, 10) if k in n]
      out.append(" ".join(parts[-3:]) if parts else n.get(4, ""))
    return out

  def roads(self, bearing, reach=25.):
    """Name of the road the car was on: the nearest one that runs the way the car went ("" none near)."""
    size, kx, out, tiles = SIZE[1], np.cos(np.radians(self.lat.mean())), [], {}
    for lat, lon, b in zip(self.lat, self.lon, bearing, strict=True):
      key = int(lon // size), int(lat // size)
      if key not in tiles:
        data = json.loads(tile(1, *key) or b"{}").get("road", [])
        seg, who = [], []
        for kind, name, flat in data:
          p = np.array(flat, float).reshape(-1, 2)
          seg.append(np.hstack([p[:-1], p[1:]]))
          who += [(kind, name)] * (len(p) - 1)
        tiles[key] = (np.vstack(seg) * UNIT * 111320. * np.array([kx, 1., kx, 1.]) if seg else np.zeros((0, 4)), who)
      s, who = tiles[key]
      if not len(s):
        out.append("")
        continue
      px, py = (lon - key[0] * size) * 111320. * kx, (lat - key[1] * size) * 111320.
      d = s[:, 2:] - s[:, :2]
      length = np.hypot(d[:, 0], d[:, 1]) + 1e-6
      u = np.clip(((px - s[:, 0]) * d[:, 0] + (py - s[:, 1]) * d[:, 1]) / length ** 2, 0., 1.)
      far = np.hypot(s[:, 0] + u * d[:, 0] - px, s[:, 1] + u * d[:, 1] - py)
      along = np.abs(np.cos(np.arctan2(d[:, 0], d[:, 1]) - b))          # a road crossing overhead runs another way
      cost = far + 30. * (1. - along) + 2. * np.array([k for k, _ in who])
      cost[far > reach] = np.inf
      k = int(np.argmin(cost))
      out.append(who[k][1] if np.isfinite(cost[k]) else "")
    return out


def places(route, segments):
  """The places a drive went through, in order: [{t, end, district, road, km}], and the name of the place at every GPS point used."""
  from drive import Drive
  if not os.path.exists(FILE):
    return {"map": False, "list": []}
  file = os.path.join(CACHE, "places", f"{route}--{len(segments)}.v{PLACES_VERSION}.json")
  if os.path.exists(file) and os.path.getmtime(file) > os.path.getmtime(FILE):
    with open(file, encoding="utf8") as f:
      return json.load(f)
  d = Drive(route, segments)
  g = d.gps[::10] if d.ok else np.zeros((0, 3))                # about one a second
  out = {"map": True, "list": []}
  if len(g) >= 3:
    t, lat, lon = g[:, 0], g[:, 1], g[:, 2]
    east, north = lon * 111320. * np.cos(np.radians(lat.mean())), lat * 111320.
    step = np.hypot(np.diff(east, prepend=east[0]), np.diff(north, prepend=north[0]))
    way = np.cumsum(step)
    # the direction over the last and next 15 m: standing still gives none by itself
    a, b = np.searchsorted(way, way - 15.), np.minimum(np.searchsorted(way, way + 15.), len(way) - 1)
    ground = Ground(lat, lon)
    road, district = ground.roads(np.arctan2(east[b] - east[a], north[b] - north[a])), ground.districts()
    runs = []
    for i in range(len(t)):
      if runs and road[i] in ("", runs[-1]["road"]) and district[i] == runs[-1]["district"]:
        runs[-1]["b"] = i
      else:
        runs.append({"a": i, "b": i, "road": road[i], "district": district[i]})
    kept = []
    for r in runs:
      if kept and way[r["b"]] - way[r["a"]] < 40. or not r["road"] and kept and r["district"] == kept[-1]["district"]:
        kept[-1]["b"] = r["b"]                                  # a crossing road or one bad fix
      elif kept and (kept[-1]["road"], kept[-1]["district"]) == (r["road"], r["district"]):
        kept[-1]["b"] = r["b"]
      else:
        kept.append(r)
    out["list"] = [{"t": round(float(t[r["a"]] - d.t[0]), 1), "end": round(float(t[r["b"]] - d.t[0]), 1), "road": r["road"], "district": r["district"],
                    "km": round(float(way[r["b"]] - way[max(r["a"] - 1, 0)]) / 1e3, 2)} for r in kept]
  os.makedirs(os.path.dirname(file), exist_ok=True)
  with open(f"{file}.{os.getpid()}.tmp", "w", encoding="utf8") as f:
    json.dump(out, f, ensure_ascii=False)
  os.replace(f"{file}.{os.getpid()}.tmp", file)
  return out


if __name__ == "__main__":
  if not os.path.exists(SOURCE):
    sys.exit("no map source: " + SOURCE)
  make()
