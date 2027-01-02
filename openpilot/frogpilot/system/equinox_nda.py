"""Equinox custom: the TmapNDA receiver, publishing equinoxNavi.

From equinox-custom, where it came from the 0.8.14 fork: the TmapNDA app talks to the comma 3 exactly as it did to the EON, UDP 2843 in,
the 'EON:ROAD_LIMIT_SERVICE:v1' announcement and replies on 2899, the route POSTed to HTTP 7713. Its logs go to /data/log/equinox/.

  equinox_auto_turn_control   the turn ahead, its lanes, and how slow to take it (AtcRunner)
  equinox_route_map           the whole route for the map on the driving screen
  equinox_map_painter         a process: paints that map
  equinox_turn_memory         a thread: where the car really begins its navigation turns (turnMemoryStart)
  equinox_camera_memory       a thread: the cameras passed before, put into the camera fields while the phone gives none (camFromMemory)

Nothing here drives. The planner caps the cruise speed (equinox_longitudinal_planner.py), modeld takes the turns (equinox_desire.py), and both
drop a message older than half a second: if this process dies, the car only loses the navigation.
"""
import json
import os
import select
import socket
import struct
import subprocess
import sys
import threading
import time
from threading import Thread

import openpilot.cereal.messaging as messaging

from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params

from openpilot.frogpilot.selfdrive.controls.lib.equinox_auto_turn_control import AUTO_DECEL_FALLBACK, AutoTurnControl, DEFAULT_MODE, \
  DEFAULT_SPEED_TURN, NO_LIMIT_KPH, STALE_S as ATC_STALE_S, auto_decel_rate
from openpilot.frogpilot.system.equinox_navi_freeze import NaviFreeze
from openpilot.frogpilot.system.equinox_navi_reconnect import NaviReconnect, SWEEP_PACE_S, Wifi, sweep_targets

try:
  import fcntl
except ImportError:  # not on Linux: no interface address, broadcast to 255.255.255.255
  fcntl = None

try:
  from openpilot.frogpilot.system.equinox_route_map import RouteMap
except Exception as e:  # numpy or http.server missing: no route map, the rest still works
  print("equinox_nda: route map unavailable:", e)
  RouteMap = None

try:
  from openpilot.frogpilot.selfdrive.controls.lib.equinox_turn_memory import recorder as turn_memory_recorder, state as turn_memory_state
except Exception as e:  # the navigation runs without it
  print("equinox_nda: turn memory unavailable:", e)
  turn_memory_recorder = turn_memory_state = None

try:
  from openpilot.frogpilot.selfdrive.controls.lib.equinox_camera_memory import recorder as camera_memory_recorder, state as camera_memory_state
except Exception as e:  # the phone's own cameras work without it
  print("equinox_nda: camera memory unavailable:", e)
  camera_memory_recorder = camera_memory_state = None


def sec_since_boot():
  return time.monotonic()


def clip(x, lo, hi):
  return max(lo, min(hi, x))


LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")

# 카메라·구간단속 목표 = 제한속도의 95% (0.8.14 CAMERA_SPEED_FACTOR). Published for the screen only.
CAMERA_SPEED_FACTOR = 0.95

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
    self.navi_ref = None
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
    held = 0
    if self.navi_ref is not None:
      held, self.navi_ref.zero_held = self.navi_ref.zero_held, 0
    if self.rx_n > 0:
      self.link_log.event('rx_stats', pkts=self.rx_n, hz=round(self.rx_n / (now - self.rx_win_t), 2),
                          max_gap_s=round(self.rx_max_gap, 2), gaps_over_1_5s=self.rx_gaps_long,
                          navi_zero_held=held)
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


# carrot_serv.py CarrotServ._get_sdi_descr() Korean table (nSdiType -> text).
SDI_DESCR_KO = {
  75: "후면 과속 단속", 76: "후면 신호·과속 단속",
  0: "신호과속", 1: "과속 (고정식)", 2: "구간단속 시작", 3: "구간단속 끝", 4: "구간단속중",
  5: "꼬리물기단속카메라", 6: "신호 단속", 7: "과속 (이동식)", 8: "고정식 과속위험 구간(박스형)",
  9: "버스전용차로구간", 10: "가변 차로 단속", 11: "갓길 감시 지점", 12: "끼어들기 금지",
  13: "교통정보 수집지점", 14: "방범용cctv", 15: "과적차량 위험구간", 16: "적재 불량 단속",
  17: "주차단속 지점", 18: "일방통행도로", 19: "철길 건널목", 20: "어린이 보호구역(스쿨존 시작 구간)",
  21: "어린이 보호구역(스쿨존 끝 구간)", 22: "과속방지턱", 23: "lpg충전소", 24: "터널 구간",
  25: "휴게소", 26: "톨게이트", 27: "안개주의 지역", 28: "유해물질 지역", 29: "사고다발",
  30: "급커브지역", 31: "급커브구간1", 32: "급경사구간", 33: "야생동물 교통사고 잦은 구간",
  34: "우측시야불량지점", 35: "시야불량지점", 36: "좌측시야불량지점", 37: "신호위반다발구간",
  38: "과속운행다발구간", 39: "교통혼잡지역", 40: "방향별차로선택지점", 41: "무단횡단사고다발지점",
  42: "갓길 사고 다발 지점", 43: "과속 사발 다발 지점", 44: "졸음 사고 다발 지점", 45: "사고다발지점",
  46: "보행자 사고다발지점", 47: "차량도난사고 상습발생지점", 48: "낙석주의지역", 49: "결빙주의지역",
  50: "병목지점", 51: "합류 도로", 52: "추락주의지역", 53: "지하차도 구간",
  54: "주택밀집지역(교통진정지역)", 55: "인터체인지", 56: "분기점", 57: "휴게소(lpg충전가능)",
  58: "교량", 59: "제동장치사고다발지점", 60: "중앙선침범사고다발지점", 61: "통행위반사고다발지점",
  62: "목적지 건너편 안내", 63: "졸음 쉼터 안내", 64: "노후경유차단속", 65: "터널내 차로변경단속",
  66: "",
}


def _apilot_int(apilot, key, default=0):
  try:
    return int(apilot.get(key, default))
  except (TypeError, ValueError):
    return default


def _apilot_text(apilot, key):
  v = apilot.get(key)
  if v is None:
    return ""
  v = str(v)
  return "" if v == "null" else v[:100]


# The turn-info box is drawn only while goPosDist and goPosTime are both > 0, so one packet
# with a 0 there (re-routing, a hiccup) would blank it: up to NAVI_ZERO_HOLD_S of such packets
# keep the last route values.
NAVI_ZERO_HOLD_S = 3.0


class NaviInfo:
  """What the onroad turn-info box shows besides the turn itself (carrot carrotMan fields)."""

  def __init__(self):
    self.route_t = None
    self.zero_held = 0
    self.clear()

  def clear(self):
    self.tbt_main_text = ""
    self.go_pos_dist = 0
    self.go_pos_time = 0
    self.sdi_descr = ""
    self.pos_road_name = ""
    self.route_t = None

  def update(self, apilot, now=None):
    if not isinstance(apilot, dict) or "nRoadLimitSpeed" not in apilot:
      return
    go_dist = _apilot_int(apilot, "nGoPosDist")
    go_time = _apilot_int(apilot, "nGoPosTime")
    if go_dist > 0 and go_time > 0:
      self.route_t = now
    elif (self.go_pos_dist > 0 and now is not None and self.route_t is not None and
          now - self.route_t < NAVI_ZERO_HOLD_S):
      self.zero_held += 1
      return
    self.tbt_main_text = _apilot_text(apilot, "szTBTMainText")
    self.go_pos_dist = go_dist
    self.go_pos_time = go_time
    self.pos_road_name = _apilot_text(apilot, "szPosRoadName")
    sdi_type = _apilot_int(apilot, "nSdiType", -1)
    sdi_dist = _apilot_int(apilot, "nSdiDist")
    self.sdi_descr = SDI_DESCR_KO.get(-1 if sdi_type == 0 and sdi_dist == 0 else sdi_type, "")


ATC_LOG_PATH = os.getenv("AUTO_TURN_LOG_PATH", os.path.join(LOG_DIR, "auto_turn.jsonl"))
ATC_LOG_INTERVAL_S = 1.0
ATC_LOG_MAX_BYTES = 2 * 1024 * 1024
ATC_PARAMS_INTERVAL_S = 1.0
# EquinoxAtcTurnEnd [s]: seconds before the point the target speed is reached (0.8.14
# AutoTurnControlTurnEnd, 0-30). The owner ran 3 s on 0.8.14, so 3 is the default here
# (the ported module's own DEFAULT_TURN_END stays 6, as in 0.8.14).
ATC_TURN_END_DEFAULT = 3

# EquinoxAtcDecelRate [0.01 m/s^2] choices. ATC_DECEL_AUTO (the setting's first step, "Auto") and
# 0 (0.8.14's value) are 자동: the slope from the learned coast decel (EquinoxCoastLearn).
# Anything else reads as 자동.
ATC_DECEL_AUTO = 10
ATC_DECEL_RATE_CHOICES = (15, 20, 25, 30, 35)
ATC_AUTO_DECEL_INTERVAL_S = 60.   # the coast learner saves once a minute
COAST_LEARN_PARAM = "EquinoxCoastLearn"


class AtcRunner:
  """0.8.14 road_speed_limiter.AtcRunner: feeds AutoTurnControl from TmapNda packets and carState,
  and logs it (/data/log/equinox/auto_turn.jsonl, one line on every change of atcType / xTurnInfo
  and one a second while a turn is pending).

  FrogPilot: carState comes from main() (one SubMaster for the process); the settings are the
  Equinox params; the decel rate is EquinoxAtcDecelRate, whose 자동 reads the coast learner's
  EquinoxCoastLearn (equinox_coast_learner.py) as 0.8.14 read CommaFollowLearn.
  """

  def __init__(self, params=None, log_path=ATC_LOG_PATH):
    self.atc = AutoTurnControl()
    self.params = params if params is not None else Params()
    self.v_ego = 0.
    self.steering_pressed = False
    self.steering_torque = 0.
    self.last_t = None
    self.params_t = -1e9
    self.auto_decel = AUTO_DECEL_FALLBACK
    self.auto_decel_t = -1e9
    self.log_path = log_path
    self.log_t = -1e9
    self.prev_key = None
    self.cap_kph = NO_LIMIT_KPH
    self.navi = NaviInfo()

  def _read_params(self, now):
    if now - self.params_t < ATC_PARAMS_INTERVAL_S:
      return
    self.params_t = now

    def get_int(key, default):
      try:
        v = self.params.get(key, return_default=True)
        return int(v) if v is not None and str(v) != "" else default
      except (TypeError, ValueError):
        return default
    mode = get_int("EquinoxAtc", DEFAULT_MODE)
    if mode not in (0, 1, 2, 3):
      mode = DEFAULT_MODE
    decel = get_int("EquinoxAtcDecelRate", ATC_DECEL_AUTO)
    if decel not in ATC_DECEL_RATE_CHOICES:
      decel = 0   # 자동
    # 자동 감속 세기: the coast learner saves once a minute.
    if now - self.auto_decel_t >= ATC_AUTO_DECEL_INTERVAL_S:
      self.auto_decel_t = now
      try:
        self.auto_decel = auto_decel_rate(self.params.get(COAST_LEARN_PARAM))
      except Exception:
        self.auto_decel = AUTO_DECEL_FALLBACK
    turn_end = get_int("EquinoxAtcTurnEnd", ATC_TURN_END_DEFAULT)
    if not 0 <= turn_end <= 30:
      turn_end = ATC_TURN_END_DEFAULT
    self.atc.set_params(mode, get_int("EquinoxAtcTurnSpeed", DEFAULT_SPEED_TURN), turn_end, decel,
                        self.auto_decel)

  def update(self, now, apilot, v_ego, steering_pressed=False, steering_torque=0., steering_angle_deg=None):
    self._read_params(now)
    self.v_ego = v_ego
    self.steering_pressed = bool(steering_pressed)
    self.steering_torque = float(steering_torque)
    if apilot is not None:
      self.atc.update_tbt(apilot, now)
      self.navi.update(apilot, now)
    if now - self.atc.last_packet_t > ATC_STALE_S:
      self.navi.clear()
    dt = 0. if self.last_t is None else clip(now - self.last_t, 0., 0.5)
    self.last_t = now
    self.cap_kph = self.atc.update(now, self.v_ego, self.v_ego * dt,
                                   self.steering_pressed, self.steering_torque, steering_angle_deg)
    self._log(now)

  def fill(self, msg):
    atc = self.atc
    msg.atcType = atc.atcType
    msg.atcDesiredSpeed = float(self.cap_kph) if self.cap_kph < NO_LIMIT_KPH else 0.
    target_kph, target_dist = atc.speed_target()
    msg.atcTargetSpeed = float(target_kph)
    msg.atcTargetDist = float(target_dist)
    msg.atcTargetTurnInfo = _i16(atc.target_turn_info())
    msg.phoneRoadLimit = _i16(atc.nRoadLimitSpeed)
    msg.xTurnInfo = _i16(atc.xTurnInfo, -1)
    msg.xDistToTurn = float(atc.xDistToTurn)
    navi = self.navi
    msg.tbtMainText = navi.tbt_main_text
    msg.goPosDist = int(clip(navi.go_pos_dist, 0, 2**31 - 1))
    msg.goPosTime = int(clip(navi.go_pos_time, 0, 2**31 - 1))
    msg.sdiDescr = navi.sdi_descr
    msg.posRoadName = navi.pos_road_name

  def _log(self, now):
    atc = self.atc
    key = (atc.atcType, atc.xTurnInfo)
    changed = key != self.prev_key
    self.prev_key = key
    pending = (atc.xTurnInfo > 0 and atc.atcType not in ("none",)) or atc.turn_hold_m > 0.
    if not (changed or (pending and now - self.log_t >= ATC_LOG_INTERVAL_S)):
      return
    self.log_t = now
    target_kph, target_dist = atc.speed_target()
    line = json.dumps({
      't': round(now, 2), 'event': 'change' if changed else 'tick',
      'mode': atc.autoTurnControl, 'kph': round(self.v_ego * 3.6, 1),
      'tbt_type': atc.nTBTTurnType, 'tbt_dist': atc.nTBTDist,
      'tbt_next_type': atc.nTBTTurnTypeNext, 'road_limit': atc.nRoadLimitSpeed,
      'turn_info': atc.xTurnInfo, 'dist': round(float(atc.xDistToTurn), 1),
      'atc': atc.atcType, 'cap_kph': None if self.cap_kph >= NO_LIMIT_KPH else round(self.cap_kph, 1),
      'target_kph': round(target_kph, 1), 'target_dist': round(target_dist, 1),
      'steer_pressed': self.steering_pressed,
      'turn_hold_m': round(atc.turn_hold_m, 1), 'turn_heading': round(atc.turn_hold_heading),
    }, separators=(',', ':'))
    path = self.log_path

    def write():
      try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if os.path.exists(path) and os.path.getsize(path) > ATC_LOG_MAX_BYTES:
          os.replace(path, path + ".1")
        with open(path, 'a') as f:
          f.write(line + "\n")
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()


SECTION_LOG_PATH = os.getenv("SECTION_LOG_PATH", os.path.join(LOG_DIR, "section.jsonl"))
SECTION_LOG_INTERVAL_S = 1.0
SECTION_LOG_TAIL_S = 30.       # keep logging this long after the section ends
SECTION_LOG_MAX_BYTES = 1024 * 1024
SECTION_SDI_TYPES = (2, 3, 4)  # 구간단속 시작 / 끝 / 구간단속중


class SectionLog:
  """/data/log/equinox/section.jsonl: section enforcement (구간단속) as TmapNda reports it, one
  line a second while a section is reported and SECTION_LOG_TAIL_S after (0.8.14 as is)."""

  def __init__(self, path=SECTION_LOG_PATH):
    self.path = path
    self.raw = {}
    self.last_pkt_t = None
    self.active = False
    self.end_t = None
    self.last_t = -1e9
    self.odo = 0.
    self.block_dist = None
    self.block_changed_odo = 0.
    self.block_changed_t = None
    self.prev_t = None

  def update(self, now, apilot, road_limit, v_ego):
    dt = 0. if self.prev_t is None else clip(now - self.prev_t, 0., 0.5)
    self.prev_t = now
    self.odo += max(0., v_ego) * dt
    if isinstance(apilot, dict) and "nRoadLimitSpeed" in apilot:
      self.last_pkt_t = now
      self.raw = {k: _int_or_none(apilot.get(k)) for k in (
        "nSdiBlockDist", "nSdiBlockSpeed", "nSdiBlockAverageSpeed", "nSdiBlockTime",
        "nSdiType", "nSdiDist", "nSdiSpeedLimit")}
      bd = self.raw["nSdiBlockDist"]
      if bd != self.block_dist:
        self.block_dist = bd
        self.block_changed_odo = self.odo
        self.block_changed_t = now
    rl = road_limit if isinstance(road_limit, dict) else {}
    sec_left = _int_or_none(rl.get("section_left_dist")) or 0
    cam_type = _int_or_none(rl.get("cam_type"))
    in_section = sec_left > 0 or (self.raw.get("nSdiBlockDist") or 0) > 0 or cam_type in SECTION_SDI_TYPES

    event = None
    if in_section and not self.active:
      event = 'start'
    elif self.active and not in_section:
      event = 'end'
      self.end_t = now
    self.active = in_section
    tail = self.end_t is not None and now - self.end_t < SECTION_LOG_TAIL_S
    if event is None:
      if not (in_section or tail) or now - self.last_t < SECTION_LOG_INTERVAL_S:
        return
      event = 'tick' if in_section else 'tail'
    self.last_t = now

    rec = {
      't': round(now, 2), 'event': event, 'kph': round(v_ego * 3.6, 1),
      'pkt_age_s': None if self.last_pkt_t is None else round(now - self.last_pkt_t, 1),
      'rl_none': road_limit is None,
      'sec_limit': _int_or_none(rl.get("section_limit_speed")), 'sec_left': sec_left,
      'sec_avg': _int_or_none(rl.get("section_avg_speed")), 'sec_time': _int_or_none(rl.get("section_left_time")),
      'cam_type': cam_type, 'cam_limit': _int_or_none(rl.get("cam_limit_speed")),
      'cam_dist': _int_or_none(rl.get("cam_limit_speed_left_dist")),
      'road_limit': _int_or_none(rl.get("road_limit_speed")),
      'block_same_m': None if self.block_changed_t is None else round(self.odo - self.block_changed_odo, 1),
      'block_same_s': None if self.block_changed_t is None else round(now - self.block_changed_t, 1),
    }
    rec.update(self.raw)
    _append_line(self.path, json.dumps(rec, separators=(',', ':')), SECTION_LOG_MAX_BYTES)


# 20 Hz loop: the turn distance is counted down by vEgo between packets. equinoxNavi goes out
# every PUBLISH_EVERY-th loop (10 Hz, its rate in services.py).
LOOP_TIMEOUT_S = 0.05
PUBLISH_EVERY = 2
SDP_INTERVAL_S = 1.0
CARSTATE_STALE_S = 1.0


def fill_navi(msg, server, turn_guide, route_map, now, link_retry=0):
  msg.active = _i16(server.active)
  # The phone's road_limit_speed is not taken: during route guidance it can keep sending one value for kilometres
  msg.isHighway = _flag(server.get_limit_val("is_highway", False))
  msg.camType = _i16(server.get_limit_val("cam_type", 0))
  msg.camLimitSpeedLeftDist = _i16(server.get_limit_val("cam_limit_speed_left_dist", 0))
  msg.camLimitSpeed = _i16(server.get_limit_val("cam_limit_speed", 0))
  msg.sectionLimitSpeed = _i16(server.get_limit_val("section_limit_speed", 0))
  msg.sectionLeftDist = _i16(server.get_limit_val("section_left_dist", 0))
  msg.camSpeedFactor = CAMERA_SPEED_FACTOR
  msg.bumpLeftDist = max(0, _i16(server.get_limit_val("bump_dist", 0)))
  msg.lastPacketAgeS = float(min(now - server.last_rx, 1e4)) if server.last_rx > 0 else -1.
  msg.linkRetry = link_retry
  if turn_memory_state is not None:
    msg.turnMemoryStart, msg.turnMemoryDist = turn_memory_state(now)
  turn_guide.fill(msg)
  msg.phoneFrozen = server.freeze.wrong(now, server.last_rx, server.last_updated)
  if msg.phoneFrozen:
    msg.sdiDescr = ""
  # Only while the phone gives nothing (equinox_camera_memory.silent). Should its data be back this moment, it counts
  camera = camera_memory_state(now) if camera_memory_state is not None else None
  if camera is not None and msg.camLimitSpeedLeftDist <= 0 and msg.sectionLeftDist <= 0 and msg.bumpLeftDist <= 0:
    msg.camType, msg.camLimitSpeed, msg.camLimitSpeedLeftDist = camera
    msg.camFromMemory = True
    msg.sdiDescr = "Remembered camera"
  if route_map is not None:
    route_map.fill(msg, now)


class MapPainter:
  """Keeps equinox_map_painter running. Its standard input closes when this process ends, and so does it."""
  LOOK_EVERY_S, AGAIN_S, STARTS_MAX = 5., 30., 10

  def __init__(self, start=lambda: subprocess.Popen([sys.executable, "-m", "openpilot.frogpilot.system.equinox_map_painter"], stdin=subprocess.PIPE)):
    self.start, self.process = start, None
    self.look_t = self.start_t = -1e9
    self.starts = 0

  def update(self, now):
    if now - self.look_t < self.LOOK_EVERY_S:
      return
    self.look_t = now
    if (self.process is None or self.process.poll() is not None) and self.starts < self.STARTS_MAX and now - self.start_t >= self.AGAIN_S:
      self.start_t = now
      self.starts += 1
      self.process = self.start()


def main():
  server = RoadLimitSpeedServer()
  pm = messaging.PubMaster(['equinoxNavi'])
  sm = messaging.SubMaster(['carState'])
  turn_guide = AtcRunner()
  server.navi_ref = turn_guide.navi
  section_log = SectionLog()
  map_painter = MapPainter()
  reconnect = NaviReconnect(server.announce_all, lambda: server.last_rx, server.link_log.event, NETWORKS_PATH, Wifi(WIFI_IFACE))
  route_map = None
  if RouteMap is not None:
    try:
      route_map = RouteMap()
    except Exception as e:
      print("equinox_nda: route map unavailable:", e)
  if turn_memory_recorder is not None:
    Thread(target=turn_memory_recorder, name="turn_memory", daemon=True).start()
  if camera_memory_recorder is not None:
    Thread(target=camera_memory_recorder, name="camera_memory", daemon=True).start()
  last_sdp_t = -1e9
  carstate_t = -1e9
  v_ego = 0.
  steering_pressed = False
  steering_torque = 0.
  steering_angle_deg = None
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
            cs = sm['carState']
            v_ego = float(cs.vEgo)
            steering_pressed = bool(cs.steeringPressed)
            steering_torque = float(cs.steeringTorque)
            steering_angle_deg = float(cs.steeringAngleDeg)
            carstate_t = now
          elif now - carstate_t > CARSTATE_STALE_S:
            v_ego = 0.  # offroad / controls down: nothing moves, no override
            steering_pressed = False
            steering_torque = 0.
            steering_angle_deg = None

          with server.lock:
            apilot, server.apilot = server.apilot, None
          change = server.freeze.update(now, apilot, v_ego)
          if change is not None:
            server.link_log.event('payload_' + change, kph=round(v_ego * 3.6, 1))
          for name, fn in (("auto turn", lambda: turn_guide.update(now, apilot, v_ego, steering_pressed, steering_torque, steering_angle_deg)),
                           ("section log", lambda: section_log.update(now, apilot, server.json_road_limit, v_ego)),
                           ("route map", lambda: route_map is not None and route_map.update(now, apilot, v_ego)),
                           ("map painter", lambda: map_painter.update(now))):
            try:
              fn()
            except Exception as e:
              print(f"equinox_nda: {name} failed:", e)

          frame += 1
          if frame % PUBLISH_EVERY == 0:
            dat = messaging.new_message('equinoxNavi', valid=True)
            fill_navi(dat.equinoxNavi, server, turn_guide, route_map, now, reconnect.state)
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
