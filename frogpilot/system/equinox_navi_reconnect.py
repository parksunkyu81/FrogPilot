"""Equinox custom: tries to get the TmapNDA phone link back while driving (used by equinox_nda).

equinox_nda already announces itself every second, so a phone on the same Wi-Fi comes back by itself. What that never
fixes is the comma 3 and the phone on two networks (12-26, 12-27: the comma 3 stayed on the home Wi-Fi with the phone on
the car's), or an announcement the phone did not hear. After LINK_TIMEOUT_S without a packet, with the car on:
  1. the announcement goes to every address of our subnet, one by one (ANSWER_S to answer);
  2. a dead Wi-Fi (the router does not answer) is connected again, once per loss;
  3. the comma 3 moves to a Wi-Fi in range on which the phone has been linked before, each once per loss. If the phone
     was linked on the present one, only after SWITCH_AFTER_LINK_S: most drops end by themselves.
Then every ROUND_S again until the phone is back. Only Wi-Fi saved on the comma 3 is used, never with its own hotspot
on, and never with the car off: the owner logs in over the home Wi-Fi then.
state is equinoxNavi.linkRetry, which the "not connected" message waits for (equinox_navi_link.EquinoxNaviLink).
"""
import ipaddress
import json
import os
import subprocess
import threading
import time

IDLE, TRYING, FAILED = 0, 1, 2   # equinoxNavi.linkRetry

LINK_TIMEOUT_S = 6.        # as equinox_nda
ANSWER_S = 4.              # the phone's packets come twice a second
ROUND_S = 15.
SWITCH_AFTER_LINK_S = 30.
SWITCH_ANSWER_S = 8.       # after a new Wi-Fi: the phone still has to hear the announcement
SCAN_S = 3.
MIN_SIGNAL = 35            # nmcli, 0..100
NETWORKS_MAX = 4
SWEEP_PACE_S = 0.004
HOTSPOT_NAME = "Hotspot"   # selfdrive/ui/qt/network/wifi_manager.cc


def sweep_targets(iface_addr, peers):
  """Every host of our subnet. Of one larger than a /24 (the car's router: a /16) only our own /24 and the known phones'."""
  if iface_addr is None:
    return []
  try:
    me = ipaddress.ip_address(iface_addr[0])
    net = ipaddress.ip_network(f"{iface_addr[0]}/{iface_addr[1]}", strict=False)
    nets = [net]
    if net.prefixlen < 24:
      nets = []
      for ip in [str(me), *peers]:
        part = ipaddress.ip_network(f"{ip}/24", strict=False)
        if part.subnet_of(net) and part not in nets:
          nets.append(part)
    return [str(ip) for n in nets for ip in n.hosts() if ip != me]
  except ValueError:
    return []


class Wifi:
  """The comma 3's Wi-Fi through nmcli. Each call gives None, False or nothing when it fails."""

  def __init__(self, iface="wlan0"):
    self.iface = iface

  @staticmethod
  def _run(args, timeout):
    try:
      r = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
      return r.stdout if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
      return None

  def _nmcli(self, *args, timeout=10.):
    return self._run(["sudo", "-n", "nmcli", "-e", "no", "-t", *args], timeout)

  def active(self):
    """(uuid, name) of the connection in use, (None, None) without one, None when unknown."""
    out = self._nmcli("-f", "UUID,DEVICE,NAME", "con", "show", "--active")
    if out is None:
      return None
    for line in out.splitlines():
      p = line.split(":", 2)
      if len(p) == 3 and p[1] == self.iface:
        return p[0], p[2]
    return None, None

  def signals(self):
    """{ssid: signal} of the networks in range, after a new scan."""
    self._nmcli("dev", "wifi", "rescan", "ifname", self.iface)
    time.sleep(SCAN_S)
    found = {}
    for line in (self._nmcli("-f", "SIGNAL,SSID", "dev", "wifi", "list", "ifname", self.iface, "--rescan", "no") or "").splitlines():
      signal, _, ssid = line.partition(":")
      if ssid and signal.isdigit():
        found[ssid] = max(int(signal), found.get(ssid, 0))
    return found

  def ssid(self, uuid):
    """None when the network is no longer saved."""
    out = self._nmcli("-g", "802-11-wireless.ssid", "con", "show", "uuid", uuid)
    return out.strip("\n") or None if out else None

  def up(self, uuid):
    return self._nmcli("--wait", "15", "con", "up", "uuid", uuid, timeout=20.) is not None

  def router_answers(self):
    """False only when there is a router and it is silent."""
    out = self._run(["ip", "route", "show", "default", "dev", self.iface], 5.)
    p = (out or "").split()
    if "via" not in p[:-1]:
      return True
    return self._run(["ping", "-c", "3", "-i", "0.3", "-W", "1", "-I", self.iface, p[p.index("via") + 1]], 6.) is not None


class NaviReconnect:
  def __init__(self, announce, last_rx, log, path, wifi=None, clock=time.monotonic, sleep=time.sleep, start=None):
    """announce(): the announcement to the whole subnet. last_rx(): the time of the phone's last packet (negative: none).
    log(name, **kw): nda_link.jsonl. path: where the Wi-Fi networks the phone was linked on are kept."""
    self.announce, self.last_rx, self.log, self.path = announce, last_rx, log, path
    self.wifi = wifi if wifi is not None else Wifi()
    self.clock, self.sleep = clock, sleep
    self.start = start if start is not None else lambda fn: threading.Thread(target=fn, daemon=True).start()

    self.state = IDLE
    self.busy = False
    self.car_on = False
    self.car_on_t = 0.
    self.was_linked = False
    self.linked_on = None     # uuid of the Wi-Fi the phone was last linked on, since this process started
    self.next_round_t = 0.
    self.restarted = False    # this loss: the present Wi-Fi was connected again
    self.tried = set()        # this loss: uuids moved to
    self.networks = self._load()

  def _load(self):
    try:
      with open(self.path) as f:
        return [u for u in json.load(f) if isinstance(u, str)][:NETWORKS_MAX]
    except (OSError, ValueError, TypeError):
      return []

  def _save(self):
    try:
      os.makedirs(os.path.dirname(self.path), exist_ok=True)
      with open(self.path, 'w') as f:
        json.dump(self.networks, f)
    except OSError:
      pass

  def _linked(self):
    rx = self.last_rx()
    return rx > 0 and self.clock() - rx < LINK_TIMEOUT_S

  def _run(self, fn):
    def work():
      try:
        fn()
      except Exception as e:
        self.log('retry_error', err=str(e)[:80])
      finally:
        self.busy = False
    self.busy = True
    self.start(work)

  def update(self, car_on):
    """Called from the receiver's loop; the work is done in a thread of its own."""
    now = self.clock()
    if car_on and not self.car_on:
      self.car_on_t = now
    self.car_on = car_on

    if self._linked():
      self.state = IDLE
      self.next_round_t = 0.
      self.restarted = False
      self.tried = set()
      if not self.was_linked and not self.busy:
        self.was_linked = True
        self._run(self._remember)
      return
    self.was_linked = False
    if not car_on:
      self.state = IDLE
      self.next_round_t = 0.
      return
    if self.busy or now < self.next_round_t or now - max(self.last_rx(), self.car_on_t) < LINK_TIMEOUT_S:
      return
    if self.state == IDLE:
      self.state = TRYING
    self._run(self._round)

  def _remember(self):
    active = self.wifi.active()
    if active is None or active[0] is None or active[1] == HOTSPOT_NAME:
      return
    self.linked_on = active[0]
    if self.networks[:1] != [active[0]]:
      self.networks = [active[0], *[u for u in self.networks if u != active[0]]][:NETWORKS_MAX]
      self._save()

  def _answered(self, seconds):
    """Waits for the phone. True also when the car was switched off: nothing more to do."""
    end = self.clock() + seconds
    while True:
      if self._linked() or not self.car_on:
        return True
      if self.clock() >= end:
        return False
      self.sleep(0.2)

  def _round(self):
    try:
      if not self._try():
        self.state = FAILED
    except Exception:
      self.state = FAILED
      raise
    finally:
      self.next_round_t = 0. if self._linked() else self.clock() + ROUND_S

  def _try(self):
    if self.state == TRYING:
      self.log('retry', step='announce')
    self.announce()
    if self._answered(ANSWER_S):
      return True

    active = self.wifi.active()
    if active is None or active[1] == HOTSPOT_NAME:
      return False
    here = active[0]
    if here is not None and not self.restarted and not self.wifi.router_answers():
      self.restarted = True
      if self._connect(here, 'same_wifi'):
        return True
    elif here is not None and here == self.linked_on and self.clock() - max(self.last_rx(), self.car_on_t) < SWITCH_AFTER_LINK_S:
      return False

    others = [u for u in self.networks if u != here and u not in self.tried]
    if not others:
      return False
    signals = self.wifi.signals()
    for uuid in others:
      if signals.get(self.wifi.ssid(uuid), 0) >= MIN_SIGNAL:
        if self._answered(0.):   # back during the scan
          return True
        self.tried.add(uuid)
        return self._connect(uuid, 'other_wifi')
    return False

  def _connect(self, uuid, step):
    ok = self.wifi.up(uuid)
    self.log('retry', step=step, ok=ok)
    if not ok:
      return False
    self.announce()
    return self._answered(SWITCH_ANSWER_S)
