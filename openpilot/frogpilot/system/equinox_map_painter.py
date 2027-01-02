"""Equinox custom: makes the route map for the driving screen, in a process of its own that equinox_nda starts.

The screen draws 20 times a second and may not wait, a map takes up to some seconds. So this process reads equinoxNavi, paints, and leaves in
/dev/shm what the screen (equinox_route_map.py in selfdrive/ui/onroad) only has to put up:

  equinox_map.json          at 10 Hz: the time, the pictures from top to bottom, and where the car is on the first one
  equinox_map_<name>.rgba   a picture: its number (u32), width, height, then the pixels

It ends with equinox_nda: its standard input closes. Nothing else depends on it.
"""
import json
import os
import struct
import sys
import threading
import time

from openpilot.frogpilot.system import equinox_map_picture as pictures
from openpilot.frogpilot.system.equinox_map_files import MapFiles, load_route

FOLDER = os.getenv("EQUINOX_MAP_OUT", "/dev/shm")
STATE = "equinox_map.json"
HEADER = "<III"

NAVI_TIMEOUT_S = 1.
REPAINT_PX = 3.                   # the driven part has grown by this much
ZOOM_REPAINT_M = 10.
RETRY_S = 1.
ZOOM_BACK_TURN, ZOOM_BACK_FORK = 230., 380.
ZOOM_CAR_M = 60.                  # the picture starts this far behind the car
ZOOM_OFF_M = 40.                  # the point moved this far on the route: made anew
ZOOM_CLOSER = .6                  # made anew closer in, once the car is this far into it

STARTING, FINISHING = 2, 3        # modelV2.meta.laneChangeState
TURNS = {1: "◀ 좌회전", 2: "▶ 우회전", 3: "◀ 왼쪽 길", 4: "▶ 오른쪽 길", 5: "회전교차로", 6: "톨게이트", 7: "유턴", 8: "도착"}
BLUE, AMBER = (90, 190, 255), (255, 190, 70)
# The phone's own words in the field that otherwise carries the destination's name
NO_GOAL = {"", "안심주행", "단속구간", "방지턱", "스쿨존", "주의구간", "카카오안내", "목적지"}
GOAL_S = 3.


class ZoomTracker:
  """When the map shows the stretch before a fork or turn instead of the whole route: from SHOW_M on until BACK_S after the point is passed and a
  lane change to its side is over (equinox-custom's equinox_route_zoom.h)."""
  HOLD_S, BACK_S, GAP_S = .5, 3., 1.5
  SHOW_M, BUILD_M, NEW_POINT_M = 500., 700., 60.

  def __init__(self):
    self.id = 0                   # one for each instruction
    self.fork = self.right = False
    self.last_t, self.last_dist = -1e9, 0.
    self.clear()

  def clear(self):
    self.known = self.show = self.build = self.changing = self.done = self.changed = False
    self.since = self.passed = self.gone = None
    self.change_t = -1e9

  def _change(self, now, state, direction):
    self.changing = state in (STARTING, FINISHING) and direction == (2 if self.right else 1)
    if self.changing and self.show:
      self.changed, self.change_t = True, now

  def update(self, now, atc_type, dist, state, direction):
    if now - self.last_t > self.GAP_S:
      self.clear()
    self.last_t = now
    fork, right, left = atc_type.startswith("fork "), " right" in atc_type, " left" in atc_type
    if "canceled" in atc_type:    # the driver said no
      self.clear()
      return
    valid = (fork or atc_type.startswith(("atc ", "turn "))) and right != left
    same = valid and self.known and fork == self.fork and right == self.right and dist <= self.last_dist + self.NEW_POINT_M
    if not valid or (self.known and not same):
      if self.show and self.known:
        self.gone = now if self.gone is None else self.gone
        self._change(now, state, direction)
        self.build = False
        if self.changing or now - max(self.gone, self.change_t) < self.BACK_S:
          return
      self.clear()
      if not valid:
        return
    if not self.known:
      self.known, self.fork, self.right = True, fork, right
      self.id += 1
    self.gone, self.last_dist = None, dist
    self._change(now, state, direction)
    if not self.show:
      if 0. < dist <= self.SHOW_M:
        self.since = now if self.since is None else self.since
        self.show = now - self.since >= self.HOLD_S
      else:
        self.since = None
    elif dist <= 0.:
      self.passed = now if self.passed is None else self.passed
      if not self.changing and now - max(self.passed, self.change_t) >= self.BACK_S:
        self.show, self.done = False, True
    self.build = self.show or (not self.done and 0. < dist <= self.BUILD_M)


class Goal:
  """The destination's name. It comes in tbtMainText, which carries other words, too: taken while a distance to the destination that fits the
  route comes with it, and once it has stood for GOAL_S."""

  def __init__(self):
    self.version, self.name, self.seen, self.seen_t = None, "", "", 0.

  def update(self, now, navi):
    if navi.routeMapVersion != self.version:
      self.version, self.name, self.seen = navi.routeMapVersion, "", ""
    text = str(navi.tbtMainText).strip()
    if text in NO_GOAL or navi.goPosTime <= 0 or not 0 < navi.goPosDist <= navi.routeMapLength * 1.02 + 500.:
      self.seen = ""
    elif text != self.seen:
      self.seen, self.seen_t = text, now
    elif now - self.seen_t >= GOAL_S:
      self.name = text
    return self.name


def distance_text(m):
  return f"{m / 1000.:.1f} km" if m >= 1000. else f"{max(round(m / 10.) * 10, 0)} m"


def info_rows(navi):
  rows = []
  if navi.xTurnInfo in TURNS and navi.xDistToTurn > 0.:
    remembered = " · 기억한 곳" if navi.turnMemoryStart > 0 else ""
    rows.append((TURNS[navi.xTurnInfo] + remembered, BLUE, distance_text(navi.xDistToTurn)))
  if navi.sectionLeftDist > 0:
    rows.append((f"구간단속 {navi.sectionLimitSpeed}", AMBER, distance_text(navi.sectionLeftDist)))
  elif navi.bumpLeftDist > 0 and not 0 < navi.camLimitSpeedLeftDist < navi.bumpLeftDist:
    rows.append(("방지턱", AMBER, distance_text(navi.bumpLeftDist)))
  elif navi.camLimitSpeedLeftDist > 0 and navi.camLimitSpeed > 0:
    rows.append((f"{'기억한 카메라' if navi.camFromMemory else '카메라'} {navi.camLimitSpeed}", AMBER, distance_text(navi.camLimitSpeedLeftDist)))
  return rows


class Output:
  def __init__(self, folder=None):
    self.folder, self.kept, self.numbers = folder or FOLDER, {}, {}
    self.count = int(time.time()) % 1000000 * 100       # goes on after a restart of this process

  def _write(self, name, data):
    path = os.path.join(self.folder, name)
    with open(path + ".new", "wb") as f:
      f.write(data)
    os.replace(path + ".new", path)

  def picture(self, name, key, make):
    """Painted and written only when the key changes."""
    if self.kept.get(name) != key:
      rgba = make()
      self.count += 1
      h, w = rgba.shape[:2]
      self._write(f"equinox_map_{name}.rgba", struct.pack(HEADER, self.count, w, h) + rgba.tobytes())
      self.kept[name], self.numbers[name] = key, (self.count, w, h)
    return [name, *self.numbers[name]]

  def state(self, now, shown, car):
    self._write(STATE, json.dumps({"t": now, "pictures": shown, "car": car}).encode())


class Painter:
  def __init__(self, files=None, route=load_route, thread=True):
    self.files, self.load_route, self.thread = files or MapFiles(), route, thread
    self.tracker, self.goal = ZoomTracker(), Goal()
    self.whole = self.zoom = None
    self.busy = False
    self.whole_t = self.zoom_t = -1e9
    self.wanted = None
    self.whole_s = -1e9

  def _make(self, job):
    def run():
      try:
        job()
      except Exception as e:
        print(f"equinox_map_painter: {type(e).__name__}: {e}")
      self.busy = False
    self.busy = True
    if self.thread:
      threading.Thread(target=run, daemon=True).start()
    else:
      run()

  def _make_whole(self, version, goal):
    route = self.load_route()
    if route.version != version:
      return
    if self.whole is None or self.whole.version != version:
      self.whole = pictures.Whole(self.files, route, goal, details=False)
    self.whole = pictures.Whole(self.files, route, goal)

  def _make_zoom(self, version, *args):
    route = self.load_route()
    if route.version == version:
      self.zoom = pictures.Zoom(self.files, route, *args)

  def update(self, now, navi, lane_change_state, lane_change_direction, out):
    """Returns (pictures, car)."""
    shown, car = [], None
    if navi.miniMapValid:
      picture, car = self._map(now, navi, lane_change_state, lane_change_direction, out)
      shown += [picture] if picture else []
    else:
      self.tracker.clear()
      self.whole = self.zoom = self.wanted = None
      if navi.goPosDist > 0 and navi.goPosTime > 0:
        shown.append(out.picture("map", "waiting", pictures.waiting_picture))
    rows = info_rows(navi)
    if rows:
      shown.append(out.picture("info", tuple(rows), lambda: pictures.info_picture(rows)))
    return shown, car

  def _map(self, now, navi, state, direction, out):
    version, s, dist = navi.routeMapVersion, navi.routeMapProgress, navi.xDistToTurn
    wanted = version, self.goal.update(now, navi)
    made = self.whole is not None and self.whole.version == version
    if not self.busy and (wanted != self.wanted or not made) and now - self.whole_t >= RETRY_S:
      self.whole_t, self.wanted = now, wanted
      self._make(lambda: self._make_whole(*wanted))

    tracker = self.tracker
    if s < 0.:                                          # not found on the route yet
      tracker.clear()
      self.zoom = None
    else:
      tracker.update(now, str(navi.atcType), dist, state, direction)
      if tracker.build:
        self._keep_zoom(now, navi, version, s, dist, made)
      elif not tracker.show:
        self.zoom = None
      zoom = self.zoom
      if tracker.show and zoom is not None and zoom.number == tracker.id and zoom.version == version:
        text = pictures.CHANGING if tracker.changing else pictures.CHANGED if tracker.changed else \
               pictures.TO_RIGHT if tracker.right else pictures.TO_LEFT
        key = "zoom", zoom, round(s / ZOOM_REPAINT_M), text
        return out.picture("map", key, lambda: zoom.picture(s, text)), self._car(zoom.driven, s, 1.5)

    whole = self.whole
    if whole is None or whole.version != version:
      return None, None
    if abs(s - self.whole_s) * whole.scale >= REPAINT_PX:
      self.whole_s = s
    picture = out.picture("map", ("whole", whole, self.whole_s, whole.texts(s)), lambda: whole.picture(s))
    return picture, self._car(whole.driven, s, 1.) if s >= 0. else None

  def _keep_zoom(self, now, navi, version, s, dist, made):
    """One picture for an instruction, and again only closer in as the car comes up to the point."""
    point = min(s + max(dist, 0.), navi.routeMapLength)
    least = ZOOM_BACK_FORK if self.tracker.fork else ZOOM_BACK_TURN
    back = max(least, dist + ZOOM_CAR_M)
    zoom = self.zoom
    mine = zoom is not None and zoom.number == self.tracker.id and zoom.version == version
    car_off = mine and 0. < dist and dist + 20. > zoom.back
    good = mine and (dist <= 0. or (abs(zoom.point_s - point) <= ZOOM_OFF_M and not car_off and (zoom.back <= least or back >= zoom.back * ZOOM_CLOSER)))
    if made and not good and not self.busy and now - self.zoom_t > (.5 if car_off or not mine else 3.):
      self.zoom_t = now
      args = self.tracker.id, point, back, str(navi.posRoadName).strip()
      self._make(lambda: self._make_zoom(version, *args))

  @staticmethod
  def _car(driven, s, size):
    at, way = driven.at(s)
    length = float((way ** 2).sum()) ** .5 or 1.
    return [round(float(v), 3) for v in (at[0], at[1], way[0] / length, way[1] / length, size)]


def main():
  import openpilot.cereal.messaging as messaging

  def end_with_parent():
    sys.stdin.buffer.read()
    os._exit(0)
  threading.Thread(target=end_with_parent, daemon=True).start()
  os.nice(15)

  sm = messaging.SubMaster(["equinoxNavi", "modelV2"])
  painter, out = Painter(), Output()
  while True:
    time.sleep(.1)
    sm.update(0)
    now = time.monotonic()
    shown, car = [], None
    if sm.recv_time["equinoxNavi"] > 0. and now - sm.recv_time["equinoxNavi"] < NAVI_TIMEOUT_S:
      meta = sm["modelV2"].meta
      shown, car = painter.update(now, sm["equinoxNavi"], meta.laneChangeState.raw, meta.laneChangeDirection.raw, out)
    out.state(time.monotonic(), shown, car)


if __name__ == "__main__":
  main()
