import json

from openpilot.frogpilot.common.tests import equinox_cases as pytest
from openpilot.frogpilot.system import equinox_navi_reconnect as nr
from openpilot.frogpilot.system.equinox_navi_reconnect import FAILED, IDLE, TRYING, NaviReconnect, Wifi, sweep_targets

HOME, CAR, CAFE = "uuid-home", "uuid-car", "uuid-cafe"
DT = 0.05


class FakeWifi:
  """Wi-Fi networks in range, one of them with the phone on it."""

  def __init__(self, sim, here, in_range, name="wifi"):
    self.sim, self.here, self.in_range, self.name, self.ups, self.router = sim, here, in_range, name, [], True

  def active(self):
    return self.here, self.name if self.here else None

  def signals(self):
    self.sim.sleep(3.)
    return {"ssid-" + u: s for u, s in self.in_range.items()}

  def ssid(self, uuid):
    return "ssid-" + uuid

  def up(self, uuid):
    self.sim.sleep(5.)
    self.ups.append(uuid)
    self.router = True
    if self.in_range.get(uuid, 0) > 0:
      self.here = uuid
      return True
    return False

  def router_answers(self):
    return self.router


class Sim:
  def __init__(self, tmp_path, here=CAR, in_range=None, known=(), phone_on=CAR, name="wifi"):
    self.path = tmp_path / "networks"
    if known:
      self.path.write_text(json.dumps(list(known)))
    self.t, self.rx, self.car_on, self.phone_on, self.sweeps, self.logs = 1000., -1e9, True, phone_on, 0, []
    self.wifi = FakeWifi(self, here, in_range if in_range is not None else {CAR: 80}, name)
    self.states = []
    # the round runs inside update(): its sleeps move the clock, and the phone's packets with it
    self.r = NaviReconnect(self.announce, lambda: self.rx, lambda n, **k: self.logs.append((n, k)), str(self.path), self.wifi,
                           clock=lambda: self.t, sleep=self.sleep, start=lambda fn: fn())

  def announce(self):
    self.sweeps += 1

  def sleep(self, seconds):
    self.t += seconds
    if self.phone_on is not None and self.wifi.here == self.phone_on and self.wifi.router:
      self.rx = self.t

  def run(self, seconds):
    end = self.t + seconds
    while self.t < end:
      self.sleep(DT)
      self.r.update(self.car_on)
      self.states.append(self.r.state)
    return self.r.state


def test_linked_does_nothing_and_remembers_the_network(tmp_path):
  s = Sim(tmp_path)
  assert s.run(60.) == IDLE
  assert s.sweeps == 0 and s.wifi.ups == []
  assert json.loads(s.path.read_text()) == [CAR]


def test_short_silence_does_nothing(tmp_path):
  s = Sim(tmp_path)
  s.run(10.)
  s.phone_on = None
  s.run(5.)
  s.phone_on = CAR
  s.run(5.)
  assert s.sweeps == 0


def test_phone_off_fails_soon_and_leaves_the_wifi_alone(tmp_path):
  s = Sim(tmp_path)
  s.run(10.)
  s.phone_on, t0 = None, s.t
  while s.r.state != FAILED:
    s.run(DT)
  assert s.t - t0 < 11.
  assert s.run(120.) == FAILED
  assert s.wifi.ups == [] and 5 <= s.sweeps <= 9


def test_comma_on_the_home_wifi_moves_to_the_cars(tmp_path):
  s = Sim(tmp_path, here=HOME, in_range={HOME: 70, CAR: 80}, known=[HOME, CAR])
  s.run(40.)
  assert s.wifi.ups == [CAR] and s.r.state == IDLE
  assert FAILED not in s.states
  assert json.loads(s.path.read_text()) == [CAR, HOME]


def test_a_drop_on_the_phones_wifi_waits_before_moving(tmp_path):
  s = Sim(tmp_path, in_range={HOME: 70, CAR: 80}, known=[CAR, HOME])
  s.run(10.)
  s.phone_on = None
  s.run(25.)
  assert s.wifi.ups == [] and s.r.state == FAILED
  s.phone_on = HOME
  s.run(40.)
  assert s.wifi.ups == [HOME] and s.r.state == IDLE


def test_each_network_once_per_loss(tmp_path):
  s = Sim(tmp_path, here=HOME, in_range={HOME: 70, CAR: 80}, known=[HOME, CAR], phone_on=None)
  s.run(600.)
  assert sorted(s.wifi.ups) == [CAR, HOME]


def test_unknown_or_weak_networks_are_not_used(tmp_path):
  s = Sim(tmp_path, here=HOME, in_range={HOME: 70, CAFE: 90, CAR: 20}, known=[HOME, CAR])
  assert s.run(120.) == FAILED
  assert s.wifi.ups == []


def test_network_that_appears_later(tmp_path):
  s = Sim(tmp_path, here=HOME, in_range={HOME: 70}, known=[CAR])
  assert s.run(40.) == FAILED
  s.wifi.in_range[CAR] = 80   # the car's router has started
  assert s.run(30.) == IDLE
  assert s.wifi.ups == [CAR]


def test_no_wifi_at_all(tmp_path):
  s = Sim(tmp_path, here=None, known=[CAR])
  assert s.run(40.) == IDLE
  assert s.wifi.ups == [CAR]


def test_dead_wifi_is_connected_again_once(tmp_path):
  s = Sim(tmp_path)
  s.run(10.)
  s.wifi.router = False
  s.run(40.)
  assert s.wifi.ups == [CAR] and s.r.state == IDLE
  s.phone_on = None
  s.wifi.up = lambda uuid: s.wifi.ups.append(uuid)
  s.wifi.router = False
  s.run(200.)
  assert s.wifi.ups == [CAR, CAR]


def test_own_hotspot_is_left_alone(tmp_path):
  s = Sim(tmp_path, here="uuid-ap", name="Hotspot", known=[CAR])
  assert s.run(120.) == FAILED
  assert s.wifi.ups == []


def test_car_off_does_nothing(tmp_path):
  s = Sim(tmp_path, here=HOME, in_range={HOME: 70, CAR: 80}, known=[HOME, CAR])
  s.car_on = False
  assert s.run(120.) == IDLE
  assert s.sweeps == 0 and s.wifi.ups == []


def test_error_counts_as_failed(tmp_path):
  s = Sim(tmp_path, phone_on=None)
  s.wifi.active = lambda: 1 / 0
  assert s.run(20.) == FAILED
  assert not s.r.busy and any(n == 'retry_error' for n, _ in s.logs)
  assert TRYING not in s.states[-1:]


def test_sweep_targets():
  t = sweep_targets(("172.30.1.5", "255.255.255.0"), ["172.30.1.6"])
  assert len(t) == 253 and "172.30.1.6" in t and "172.30.1.5" not in t
  t = sweep_targets(("172.16.3.9", "255.255.0.0"), ["172.16.0.104", "172.16.0.100", "172.30.1.6"])
  assert len(t) == 253 + 254 and "172.16.0.104" in t and "172.30.1.6" not in t
  assert len(sweep_targets(("172.20.10.3", "255.255.255.240"), [])) == 13
  assert sweep_targets(None, []) == [] and sweep_targets((None, None), []) == []


def test_nmcli_output(monkeypatch):
  out = {"con": "u1:cdc-wdm0:lte\nu2:wlan0:openpilot connection a:b\n", "dev": "72:a:b\n40:a:b\n55:\n60:PSK-car\n"}
  monkeypatch.setattr(nr.time, "sleep", lambda s: None)
  w = Wifi()
  w._nmcli = lambda *a, **k: out["con" if "con" in a else "dev"]
  assert w.active() == ("u2", "openpilot connection a:b")
  assert w.signals() == {"a:b": 72, "PSK-car": 60}
  w._nmcli = lambda *a, **k: None
  assert w.active() is None and w.signals() == {} and w.ssid("u") is None and not w.up("u")


TestEquinoxNaviReconnect = pytest.collect(globals())
