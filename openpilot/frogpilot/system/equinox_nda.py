"""Equinox custom: the TmapNDA receiver, publishing equinoxNavi.

From equinox-custom, where it came from the 0.8.14 fork: the TmapNDA app talks to the comma 3 exactly as it did to the EON, UDP 2843 in,
the 'EON:ROAD_LIMIT_SERVICE:v1' announcement and replies on 2899. Its logs go to /data/log/equinox/.

On openpilot 1.0 it only tells so far whether the car is on a motorway, for the pedal level (equinox_pedal_level.py). Cameras, sections,
speed bumps, turns, the route map, and the memories of turns and cameras are not ported yet; normalize_road_limit already reads some of them.
A message older than NAVI_TIMEOUT_S counts for nothing in the planner, so if this process dies only the motorway is lost.
"""
import json
import os
import select
import socket
import struct
import threading
import time
from threading import Thread

import openpilot.cereal.messaging as messaging
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params

from openpilot.frogpilot.system.equinox_navi_freeze import NaviFreeze
from openpilot.frogpilot.system.equinox_navi_reconnect import NaviReconnect, SWEEP_PACE_S, Wifi, sweep_targets

try:
  import fcntl
except ImportError:  # not on Linux: no interface address, broadcast to 255.255.255.255
  fcntl = None


def sec_since_boot():
  return time.monotonic()


def clip(x, lo, hi):
  return max(lo, min(hi, x))


LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")

UDP_RECV_BUFFER = 65535      # TmapNda는 road_limit + apilot(전체 TBT/SDI)을 한 패킷으로 보내 2KB를 넘을 수 있음
SPEED_BUMP_CAM_TYPE = 22
SPEED_BUMP_DEFAULT_LIMIT = 10  # 방지턱 제한속도가 0으로 올 때 대체값
SECTION_KEYS = ("section_limit_speed", "section_left_dist", "section_avg_speed", "section_left_time")

SERVICE_ANNOUNCEMENT = 'EON:ROAD_LIMIT_SERVICE:v1'.encode()  # what TmapNDA listens for: unchanged


class Port:
  BROADCAST_PORT = 2899
  RECEIVE_PORT = 2843
  LOCATION_PORT = BROADCAST_PORT


def _int_or_none(v):
  try:
    return int(v)
  except (TypeError, ValueError):
    return None


def _i16(v, default=0):
  """A phone value for an Int16 field: numbers and numeric strings rounded and
  clamped, anything else the default. capnp raises on None, text, a fraction
  or an out-of-range value."""
  try:
    return int(clip(int(round(float(v))), -32768, 32767))
  except (TypeError, ValueError, OverflowError):
    return default


def _flag(v):
  if isinstance(v, str):
    return v.strip().lower() in ("1", "true", "yes")
  try:
    return bool(v)
  except Exception:
    return False


def normalize_road_limit(road_limit, apilot=None):
  """송신 앱마다 다른 road_limit 해석을 이 수신기 기준으로 맞춘다 (0.8.14 그대로).

  apilot(TmapNda가 같이 보내는 원본 TBT/SDI)이 있으면:
    - section_*는 버린다. TmapNda는 여기에 '두 번째 카메라'(secondSDIInfo) 값을 넣는다.
    - 대신 첫 번째 SDI의 nSdiBlockDist / nSdiBlockSpeed(실제 구간단속)로 section_*를 다시 만든다.
    - is_highway는 apilot.nRoadClass, 없으면 apilot.roadcate(0, 1 = 고속도로)로 판단한다.
  공통:
    - 방지턱(cam_type 22)의 제한속도가 0 이하면 SPEED_BUMP_DEFAULT_LIMIT로 대체한다.
    - bump_dist: 두 SDI 칸 중 가까운 방지턱까지 거리(없으면 0).
  """
  if not isinstance(road_limit, dict):
    return road_limit
  out = dict(road_limit)

  if isinstance(apilot, dict):
    for k in SECTION_KEYS:
      out.pop(k, None)

    block_dist = _int_or_none(apilot.get("nSdiBlockDist"))
    block_speed = _int_or_none(apilot.get("nSdiBlockSpeed"))
    if block_dist is not None and block_speed is not None and block_dist > 0 and block_speed > 0:
      out["section_limit_speed"] = block_speed
      out["section_left_dist"] = block_dist
      avg = _int_or_none(apilot.get("nSdiBlockAverageSpeed"))
      left_time = _int_or_none(apilot.get("nSdiBlockTime"))
      if avg is not None:
        out["section_avg_speed"] = avg
      if left_time is not None:
        out["section_left_time"] = left_time

    road_class = _int_or_none(apilot.get("nRoadClass"))
    if road_class is None or road_class < 0:
      road_class = _int_or_none(apilot.get("roadcate"))
    if road_class is not None and road_class >= 0:
      out["is_highway"] = road_class <= 1

  first_is_bump = _int_or_none(out.get("cam_type")) == SPEED_BUMP_CAM_TYPE
  if first_is_bump:
    limit = _int_or_none(out.get("cam_limit_speed"))
    if limit is None or limit <= 0:
      out["cam_limit_speed"] = SPEED_BUMP_DEFAULT_LIMIT

  bump_dist = None
  if first_is_bump:
    bump_dist = _int_or_none(out.get("cam_limit_speed_left_dist"))
  elif isinstance(apilot, dict) and _int_or_none(apilot.get("nSdiPlusType")) == SPEED_BUMP_CAM_TYPE:
    bump_dist = _int_or_none(apilot.get("nSdiPlusDist"))
  out["bump_dist"] = bump_dist if bump_dist is not None and bump_dist > 0 else 0

  return out


ANNOUNCE_SEARCH_S = 1.0     # announcement period while no phone is talking
ANNOUNCE_LINKED_S = 5.0     # and once one is (main() also answers it every 1 s)
LINK_TIMEOUT_S = 6.0        # same as check(): no packet this long = not linked
RX_STATS_WINDOW_S = 60.
RX_STATS_LONG_GAP_S = 1.5   # TmapNda sends about 2 road_limit packets a second
ANNOUNCE_MAX_NEIGHBOURS = 16
LAST_PEER_PATH = os.getenv("NDA_LAST_PEER_PATH", os.path.join(LOG_DIR, "nda_last_peer"))
NETWORKS_PATH = os.getenv("NDA_NETWORKS_PATH", os.path.join(LOG_DIR, "nda_networks"))
NDA_LINK_LOG_PATH = os.getenv("NDA_LINK_LOG_PATH", os.path.join(LOG_DIR, "nda_link.jsonl"))
NDA_LINK_LOG_MAX_BYTES = 512 * 1024
PEERS_MAX = 4               # phones remembered, one per network in practice
WIFI_IFACE = os.getenv("EQUINOX_NDA_IFACE", "wlan0")


def _append_line(path, line, max_bytes):
  """Append one line in a background thread, rotating the file to .1 past max_bytes."""
  def write():
    try:
      os.makedirs(os.path.dirname(path), exist_ok=True)
      if os.path.exists(path) and os.path.getsize(path) > max_bytes:
        os.replace(path, path + ".1")
      with open(path, 'a') as f:
        f.write(line + "\n")
    except Exception:
      pass
  threading.Thread(target=write, daemon=True).start()


def _ip4(ip):
  return struct.unpack('!I', socket.inet_aton(ip))[0]


def load_last_peers(path=None):
  """Recent phone addresses, newest first."""
  try:
    with open(path or LAST_PEER_PATH) as f:
      text = f.read().strip()
    peers = json.loads(text) if text.startswith('[') else [text]
    out = []
    for ip in peers:
      socket.inet_aton(ip)
      if ip not in out:
        out.append(ip)
    return out[:PEERS_MAX]
  except Exception:
    return []


def save_last_peers(peers, path=None):
  try:
    path = path or LAST_PEER_PATH
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
      f.write(json.dumps(peers[:PEERS_MAX]))
  except Exception:
    pass


def announce_unicast_targets(peers, iface_addr, arp_path='/proc/net/arp', iface=WIFI_IFACE):
  """Hosts to send the announcement to directly: the remembered phones and the complete
  ARP entries of the Wi-Fi interface, all inside its own subnet (iface_addr = (ip, netmask),
  None when unknown: no filter)."""
  if isinstance(peers, str):
    peers = [peers]
  peers = peers or []

  def same_net(ip):
    if iface_addr is None:
      return True
    try:
      my_ip, mask = iface_addr
      return (_ip4(ip) & _ip4(mask)) == (_ip4(my_ip) & _ip4(mask)) and ip != my_ip
    except Exception:
      return False

  out = []
  for ip in peers:
    if ip and ip not in out and same_net(ip):
      out.append(ip)
  try:
    with open(arp_path) as f:
      next(f)
      for line in f:
        p = line.split()
        if len(p) >= 6 and p[5] == iface and p[2] == '0x2' and p[0] not in out and same_net(p[0]):
          out.append(p[0])
          if len(out) >= ANNOUNCE_MAX_NEIGHBOURS:
            break
  except Exception:
    pass
  return out


class NdaLinkLog:
  """/data/log/equinox/nda_link.jsonl: when the process started, which broadcast address it
  announced on, when the phone's first packet came and from where, and when the link went
  silent. A few lines per drive."""

  def __init__(self, path=None):
    self.path = path or NDA_LINK_LOG_PATH
    self.t0 = sec_since_boot()
    self.lost_logged = False
    self._once = set()

  def event(self, name, once=False, **kw):
    if once:
      if name in self._once:
        return
      self._once.add(name)
    if name == 'lost':
      self.lost_logged = True
    elif name == 'linked':
      self.lost_logged = False
    now = sec_since_boot()
    rec = {'t': round(now, 2), 'wall': time.strftime('%Y-%m-%dT%H:%M:%S'), 'since_start_s': round(now - self.t0, 1), 'event': name}
    rec.update(kw)
    _append_line(self.path, json.dumps(rec, separators=(',', ':')), NDA_LINK_LOG_MAX_BYTES)


class RoadLimitSpeedServer:
  def __init__(self, start_threads=True, params=None):
    self.json_road_limit = None
    self.active = 0
    self.last_updated = 0
    self.last_updated_active = 0
    self.last_exception = None
    self.lock = threading.Lock()
    self.remote_addr = None
    self.apilot = None   # latest TmapNda apilot not yet consumed by main()
    self.freeze = NaviFreeze()

    self.remote_gps_addr = None

    self.last_rx = -1e9
    self.rx_win_t = None
    self.rx_n = 0
    self.rx_last_pkt = None
    self.rx_max_gap = 0.
    self.rx_gaps_long = 0
    self.peers = load_last_peers()
    self.last_peer_ip = self.peers[0] if self.peers else None
    self.link_log = NdaLinkLog()
    self.link_log.event('start', last_peer=self.last_peer_ip, peers=self.peers)

    if start_threads:
      Thread(target=self.broadcast_thread, daemon=True).start()

      self.gps_service = get_gps_location_service(params if params is not None else Params())
      self.gps_sm = messaging.SubMaster([self.gps_service])
      self.gps_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
      self.gps_event = threading.Event()
      Thread(target=self.gps_thread, daemon=True).start()

  def gps_thread(self):
    try:
      period = 1.0
      wait_time = period
      i = 0.
      frame = 1
      start_time = sec_since_boot()
      while True:
        self.gps_event.wait(wait_time)
        self.gps_timer()

        now = sec_since_boot()
        error = (frame * period - (now - start_time))
        i += error * 0.1
        wait_time = clip(period + error * 0.5 + i, 0.8, 1.0)
        frame += 1
    except Exception as e:
      self.link_log.event('gps_thread_exit', err=str(e)[:80])

  def gps_timer(self):
    """Answer the phone's request_gps with the comma 3 fix (the field order is the 0.8.14 one,
    which TmapNDA reads by position; accuracy is horizontalAccuracy here)."""
    try:
      if self.remote_gps_addr is not None:
        self.gps_sm.update(0)
        if self.gps_sm.updated[self.gps_service]:
          location = self.gps_sm[self.gps_service]
          if location.hasFix and location.horizontalAccuracy < 10.:
            json_location = json.dumps({"location": [
              location.latitude,
              location.longitude,
              location.altitude,
              location.speed,
              location.bearingDeg,
              location.horizontalAccuracy,
              location.unixTimestampMillis,
              location.verticalAccuracy,
              location.bearingAccuracyDeg,
              location.speedAccuracy,
            ]})
            address = (self.remote_gps_addr[0], Port.LOCATION_PORT)
            self.gps_socket.sendto(json_location.encode(), address)
    except Exception:
      self.remote_gps_addr = None

  @staticmethod
  def _ioctl_addr(code, iface=WIFI_IFACE):
    if fcntl is None:
      return None
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
      req = struct.pack('256s', iface.encode('utf-8'))
      return socket.inet_ntoa(fcntl.ioctl(s.fileno(), code, req)[20:24])
    finally:
      s.close()

  @classmethod
  def get_iface_addr(cls, iface=WIFI_IFACE):
    """(ipv4, netmask) of iface, or None when it has no address."""
    try:
      return cls._ioctl_addr(0x8915, iface), cls._ioctl_addr(0x891b, iface)  # SIOCGIFADDR, SIOCGIFNETMASK
    except Exception:
      return None

  @classmethod
  def get_broadcast_address(cls, iface=WIFI_IFACE):
    if fcntl is None:
      return '255.255.255.255'
    try:
      return cls._ioctl_addr(0x8919, iface)  # SIOCGIFBRDADDR
    except Exception:
      return None

  def broadcast_thread(self):
    # The phone only learns the device's address from this announcement. Until a phone talks:
    # every 1 s, as a broadcast plus unicasts to the last phones and the Wi-Fi neighbours
    # (phones in power save drop most broadcast frames). Once linked, main() answers the phone
    # every 1 s already, so only the 5 s broadcast stays.
    broadcast_address = None
    last_sent = -1e9

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        while True:
          now = sec_since_boot()
          linked = now - self.last_rx < LINK_TIMEOUT_S
          interval = ANNOUNCE_LINKED_S if linked else ANNOUNCE_SEARCH_S
          if now - last_sent >= interval:
            last_sent = now
            try:
              address = self.get_broadcast_address()
              if address != broadcast_address:
                self.link_log.event('bcast_addr', addr=address, prev=broadcast_address)
                broadcast_address = address
              if broadcast_address is not None:
                sock.sendto(SERVICE_ANNOUNCEMENT, (broadcast_address, Port.BROADCAST_PORT))
                if not linked:
                  for ip in announce_unicast_targets(self.peers, self.get_iface_addr()):
                    try:
                      sock.sendto(SERVICE_ANNOUNCEMENT, (ip, Port.BROADCAST_PORT))
                    except Exception:
                      pass
            except Exception as e:
              self.link_log.event('bcast_error', err=str(e)[:80], once=True)
          time.sleep(ANNOUNCE_SEARCH_S)

      except Exception as e:
        self.link_log.event('bcast_thread_exit', err=str(e)[:80])

  def announce_all(self):
    """The announcement to every address of our subnet (equinox_navi_reconnect: about 1 s, not from the main loop)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      for ip in sweep_targets(self.get_iface_addr(), self.peers):
        try:
          sock.sendto(SERVICE_ANNOUNCEMENT, (ip, Port.BROADCAST_PORT))
        except OSError:
          pass
        time.sleep(SWEEP_PACE_S)

  def send_sdp(self, sock):
    try:
      if self.remote_addr is not None:
        sock.sendto(SERVICE_ANNOUNCEMENT, (self.remote_addr[0], Port.BROADCAST_PORT))
    except Exception:
      pass

  def udp_recv(self, sock, timeout=1.):
    ret = False
    try:
      ready = select.select([sock], [], [], timeout)
      ret = bool(ready[0])
      if ret:
        data, self.remote_addr = sock.recvfrom(UDP_RECV_BUFFER)
        self.handle_packet(data, sock)
    except Exception as e:
      # Keep the last good data; check() still clears it after 6 s of silence.
      self.link_log.event('recv_error', once=True, err=str(e)[:80])
    return ret

  def handle_packet(self, data, sock=None):
    self._note_rx(self.remote_addr[0])
    try:
      json_obj = json.loads(data.decode())
    except (UnicodeDecodeError, ValueError) as e:
      json_obj = None
      bad = 'not JSON: %s' % str(e)[:60]
    else:
      bad = None if isinstance(json_obj, dict) else 'JSON %s, not an object' % type(json_obj).__name__
    if bad is not None:
      # Drop this packet only: clearing json_road_limit would lift every limit until the next good packet.
      self.link_log.event('bad_packet', once=True, why=bad, size=len(data))
      return False

    # Destination packets ('cmd', 'nav_destination') are ignored; 'cmd' is never run in a shell.

    if 'request_gps' in json_obj:
      self.remote_gps_addr = self.remote_addr if json_obj['request_gps'] == 1 else None

    if 'echo' in json_obj and sock is not None:
      try:
        sock.sendto(json.dumps(json_obj["echo"]).encode(), (self.remote_addr[0], Port.BROADCAST_PORT))
      except Exception:
        pass

    with self.lock:
      if 'active' in json_obj:
        self.active = json_obj['active']
        self.last_updated_active = sec_since_boot()

      if 'road_limit' in json_obj:
        self.json_road_limit = normalize_road_limit(json_obj['road_limit'], json_obj.get('apilot'))
        self.last_updated = sec_since_boot()
        self._rx_stat(self.last_updated)
        apilot = json_obj.get('apilot')
        if isinstance(apilot, dict):
          self.apilot = apilot
    return True

  def _note_rx(self, ip):
    now = sec_since_boot()
    gap = now - self.last_rx
    if gap >= LINK_TIMEOUT_S:
      self.link_log.event('linked', ip=ip, after_s=None if self.last_rx < 0 else round(gap, 1))
    self.last_rx = now
    if ip != self.last_peer_ip:
      self.last_peer_ip = ip
      self.peers = ([ip] + [p for p in self.peers if p != ip])[:PEERS_MAX]
      save_last_peers(self.peers)

  def _rx_stat(self, now):
    if self.rx_win_t is None:
      self.rx_win_t = now
    if self.rx_last_pkt is not None:
      gap = now - self.rx_last_pkt
      if gap < LINK_TIMEOUT_S:
        self.rx_max_gap = max(self.rx_max_gap, gap)
        if gap >= RX_STATS_LONG_GAP_S:
          self.rx_gaps_long += 1
    self.rx_last_pkt = now
    self.rx_n += 1

  def _rx_stats_flush(self, now):
    if self.rx_win_t is None or now - self.rx_win_t < RX_STATS_WINDOW_S:
      return
    if self.rx_n > 0:
      self.link_log.event('rx_stats', pkts=self.rx_n, hz=round(self.rx_n / (now - self.rx_win_t), 2),
                          max_gap_s=round(self.rx_max_gap, 2), gaps_over_1_5s=self.rx_gaps_long)
    self.rx_win_t = now if self.rx_n > 0 else None
    self.rx_n = 0
    self.rx_max_gap = 0.
    self.rx_gaps_long = 0

  def check(self):
    now = sec_since_boot()
    self._rx_stats_flush(now)
    if self.last_rx > 0 and now - self.last_rx >= LINK_TIMEOUT_S and not self.link_log.lost_logged:
      self.link_log.event('lost', silent_s=round(now - self.last_rx, 1))
    if now - self.last_updated > 6.:
      with self.lock:
        self.json_road_limit = None
    if now - self.last_updated_active > 6.:
      self.active = 0

  def get_limit_val(self, key, default=None):
    if self.freeze.frozen:
      return default   # the camera or section of a packet that stands still has long been passed
    road_limit = self.json_road_limit
    if isinstance(road_limit, dict) and key in road_limit:
      return road_limit[key]
    return default


# 20 Hz loop, equinoxNavi goes out every PUBLISH_EVERY-th time (10 Hz, its rate in services.py).
LOOP_TIMEOUT_S = 0.05
PUBLISH_EVERY = 2
SDP_INTERVAL_S = 1.0
CARSTATE_STALE_S = 1.0


def fill_navi(msg, server, now, link_retry=0):
  msg.active = _i16(server.active)
  msg.isHighway = _flag(server.get_limit_val("is_highway", False))
  msg.lastPacketAgeS = float(min(now - server.last_rx, 1e4)) if server.last_rx > 0 else -1.
  msg.linkRetry = link_retry
  msg.phoneFrozen = server.freeze.wrong(now, server.last_rx, server.last_updated)


def main():
  server = RoadLimitSpeedServer()
  pm = messaging.PubMaster(['equinoxNavi'])
  sm = messaging.SubMaster(['carState'])
  reconnect = NaviReconnect(server.announce_all, lambda: server.last_rx, server.link_log.event, NETWORKS_PATH, Wifi(WIFI_IFACE))
  last_sdp_t = -1e9
  carstate_t = -1e9
  v_ego = 0.
  frame = 0

  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    try:
      sock.bind(('0.0.0.0', Port.RECEIVE_PORT))
      sock.setblocking(False)

      loop_errors = {}
      while True:
        try:
          server.udp_recv(sock, LOOP_TIMEOUT_S)

          now = sec_since_boot()
          sm.update(0)
          if sm.updated['carState']:
            v_ego = float(sm['carState'].vEgo)
            carstate_t = now
          elif now - carstate_t > CARSTATE_STALE_S:
            v_ego = 0.  # offroad / controls down: nothing moves

          with server.lock:
            apilot, server.apilot = server.apilot, None
          change = server.freeze.update(now, apilot, v_ego)
          if change is not None:
            server.link_log.event('payload_' + change, kph=round(v_ego * 3.6, 1))
          frame += 1
          if frame % PUBLISH_EVERY == 0:
            dat = messaging.new_message('equinoxNavi', valid=True)
            fill_navi(dat.equinoxNavi, server, now, reconnect.state)
            pm.send('equinoxNavi', dat)

          if now - last_sdp_t >= SDP_INTERVAL_S:
            last_sdp_t = now
            server.send_sdp(sock)
          server.check()
          reconnect.update(now - carstate_t <= CARSTATE_STALE_S)
        except Exception as e:
          # One bad iteration must not end the process.
          now = sec_since_boot()
          key = type(e).__name__ + ':' + str(e)[:60]
          if now - loop_errors.get(key, -1e9) >= 60.:
            loop_errors[key] = now
            server.link_log.event('loop_error', err=key)
            print("equinox_nda: loop error:", key)
          time.sleep(LOOP_TIMEOUT_S)

    except Exception as e:
      server.last_exception = e
      server.link_log.event('main_exit', err=str(e)[:80])
      raise


if __name__ == "__main__":
  main()
