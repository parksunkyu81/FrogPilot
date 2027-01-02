"""Equinox custom: what the TmapNDA receiver makes of the phone's packets (equinox_nda.py)."""
import json
import socket

from types import SimpleNamespace as N

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.system import equinox_nda as nda


def receiver(tmp_path, monkeypatch):
  for name in ("NDA_LINK_LOG_PATH", "LAST_PEER_PATH"):
    monkeypatch.setattr(nda, name, str(tmp_path / name))
  monkeypatch.setattr(nda, "_append_line", lambda *_: None)
  return nda.RoadLimitSpeedServer(start_threads=False)


def published(server, now):
  msg = N()
  nda.fill_navi(msg, server, now)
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


TestEquinoxNda = pytest.collect(globals())
