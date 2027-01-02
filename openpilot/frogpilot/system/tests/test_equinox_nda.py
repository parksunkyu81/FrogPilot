"""Equinox custom: what the TmapNDA receiver makes of the phone's packets (equinox_nda.py)."""
import json
import socket

from types import SimpleNamespace as N

from openpilot.cereal import custom
from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.system import equinox_nda as nda


def receiver(tmp_path, monkeypatch):
  for name in ("NDA_LINK_LOG_PATH", "LAST_PEER_PATH"):
    monkeypatch.setattr(nda, name, str(tmp_path / name))
  monkeypatch.setattr(nda, "_append_line", lambda *_: None)
  return nda.RoadLimitSpeedServer(start_threads=False)


def published(server, now):
  msg = N()
  nda.fill_navi(msg, server, nda.AtcRunner(N(get=lambda *_, **__: None)), None, now)
  return msg


def packet(**apilot):
  return json.dumps({"active": 1, "road_limit": {"road_limit_speed": 100, "is_highway": False}, "apilot": apilot}).encode()


@pytest.mark.parametrize("apilot,want", [({"nRoadClass": 0}, True), ({"nRoadClass": 1}, True), ({"nRoadClass": 2}, False), ({"roadcate": 1}, True),
                                         ({"nRoadClass": -1, "roadcate": 5}, False), ({}, False), ({"nRoadClass": None}, False)])
def test_motorway_of_a_packet_from_the_phone(tmp_path, monkeypatch, apilot, want):
  server = receiver(tmp_path, monkeypatch)
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as car, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as phone:
    car.bind(("127.0.0.1", 0))
    phone.sendto(packet(**apilot), car.getsockname())
    assert server.udp_recv(car, 2.)
  msg = published(server, nda.sec_since_boot())
  assert msg.active == 1 and msg.isHighway == want and 0. <= msg.lastPacketAgeS < 1. and not msg.phoneFrozen


def test_silence_and_bad_packets_end_it(tmp_path, monkeypatch):
  server, now = receiver(tmp_path, monkeypatch), 100.
  monkeypatch.setattr(nda, "sec_since_boot", lambda: now)
  msg = published(server, now)
  assert not msg.active and not msg.isHighway and msg.lastPacketAgeS == -1.
  server.remote_addr = ("192.168.0.2", 1)
  assert server.handle_packet(packet(nRoadClass=0))
  for bad in (b"{", b"[1]", b"\xff"):
    assert not server.handle_packet(bad)
  server.check()
  assert published(server, now).isHighway and server.peers == ["192.168.0.2"]
  now = 107.
  server.check()
  msg = published(server, now)
  assert not msg.active and not msg.isHighway


def test_a_packet_that_stands_still_is_no_motorway(tmp_path, monkeypatch):
  server = receiver(tmp_path, monkeypatch)
  server.remote_addr = ("192.168.0.2", 1)
  server.handle_packet(packet(nRoadClass=0))
  server.freeze.frozen = True
  msg = published(server, nda.sec_since_boot())
  assert msg.phoneFrozen and not msg.isHighway


def test_strange_link_states_do_not_stop_it():
  assert [nda._i16(x) for x in (None, "3", 2.6, "x", 1e9)] == [0, 3, 3, 0, 32767]


def test_the_phones_camera_section_and_turn(tmp_path, monkeypatch):
  server = receiver(tmp_path, monkeypatch)
  server.remote_addr = ("192.168.0.2", 1)
  settings = {"EquinoxAtc": 2, "EquinoxAtcTurnSpeed": 20, "EquinoxAtcTurnEnd": 0, "EquinoxAtcDecelRate": 20}
  guide = nda.AtcRunner(N(get=lambda key, **_: settings.get(key)), str(tmp_path / "log"))
  limit = {"road_limit_speed": 50, "cam_type": 1, "cam_limit_speed": 60, "cam_limit_speed_left_dist": 400}
  apilot = {"nTBTTurnType": 12, "nTBTDist": 150, "nRoadLimitSpeed": 50, "nGoPosDist": 5000, "nGoPosTime": 600, "szPosRoadName": "시청로"}
  assert server.handle_packet(json.dumps({"active": 1, "road_limit": limit, "apilot": apilot}).encode())
  server.check()
  now, msg = nda.sec_since_boot(), custom.EquinoxNavi.new_message()
  for i in range(20):
    guide.update(now + i * .05, server.apilot if i == 0 else None, 50. / 3.6)
  nda.fill_navi(msg, server, guide, None, now + 1.)
  assert (msg.camType, msg.camLimitSpeed, msg.camLimitSpeedLeftDist, msg.sectionLeftDist, msg.bumpLeftDist) == (1, 60, 400, 0, 0)
  assert msg.xTurnInfo == 1 and 130. < msg.xDistToTurn < 145. and msg.atcTargetSpeed == 20. and 20. < msg.atcDesiredSpeed < 50.
  assert "left" in str(msg.atcType) and msg.goPosDist == 5000 and msg.posRoadName == "시청로"


def test_the_map_painter_is_started_again_but_not_for_ever():
  started = []

  def start():
    started.append(N(poll=lambda: None))
    return started[-1]
  painter = nda.MapPainter(start)
  for t in range(0, 100):
    painter.update(float(t))
  assert len(started) == 1
  for t in range(100, 2000):
    started[-1].poll = lambda: 1
    painter.update(float(t))
  assert len(started) == painter.STARTS_MAX


TestEquinoxNda = pytest.collect(globals())
