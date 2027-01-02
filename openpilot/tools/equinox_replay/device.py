"""Finds the comma 3 on the network this PC is in, and logs in to it. The laptop meets it at home and on the phone's hotspot, with another
address each time: the address that worked last is kept, and when none answers the PC's own network is searched.

The first comma 3 that lets the owner's key in is remembered by its host key (replay_cache/known_hosts), whatever its address. Another
device that takes its address is refused.
"""
import ipaddress
import json
import os
import shutil
import socket
import subprocess
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor

from config import CACHE, DEVICE, SSH_KEY

NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
USER, _, HOME = DEVICE.rpartition("@")
USER = USER or "comma"
SAVED = os.path.join(CACHE, "device.json")
KNOWN = CACHE.replace("\\", "/") + "/known_hosts"
# True in the comma 3's shell only when it says that the car is off. openpilot 1.0 has no IsOnroad any more; without an answer the car counts as driven.
PARKED = '[ "$(cat /data/params/d/IsOffroad 2>/dev/null)" = 1 ]'
ASK = f"cat /sys/firmware/devicetree/base/model 2>/dev/null | tr -d '\\0'; echo; {PARKED} && echo 0 || echo 1"


class DeviceError(Exception):
  """Shown to the owner as it is."""


_ssh = None
_ssh_lock = threading.Lock()


def ssh_exe():
  """Windows' own ssh ignores a key other users of the PC may read, as every file outside the user's folder is. The one that comes with Git takes it."""
  global _ssh
  with _ssh_lock:
    if _ssh is None:
      if not os.path.exists(SSH_KEY):
        raise DeviceError(f"SSH 키가 없습니다: {SSH_KEY}")
      git = shutil.which("git")
      root = os.path.dirname(os.path.dirname(git)) if git else ""
      found = [shutil.which("ssh"), *(os.path.join(r, "usr/bin/ssh.exe") for r in (root, os.path.dirname(root), "C:/Program Files/Git"))]
      for exe in found:
        if exe and os.path.exists(exe) and _reads_key(exe):
          _ssh = exe
          break
      else:
        raise DeviceError(f"SSH 키를 읽을 수 없습니다: {SSH_KEY}. 키 파일의 권한을 확인하거나 Git for Windows를 설치해 주세요.")
    return _ssh


def _reads_key(exe):
  keygen = os.path.join(os.path.dirname(exe), "ssh-keygen" + os.path.splitext(exe)[1])
  try:
    return subprocess.run([keygen, "-y", "-P", "", "-f", SSH_KEY], stdin=subprocess.DEVNULL, capture_output=True, timeout=15, check=False,
                          creationflags=NO_WINDOW).returncode == 0
  except (OSError, subprocess.TimeoutExpired):
    return False


def ssh(host, known=KNOWN):
  known = known.replace("\\", "/")
  known = f'"{known}"' if " " in known else known          # ssh splits it at spaces, and Git's ssh refuses quotes without one
  return [ssh_exe(), "-i", SSH_KEY, "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3",
          "-o", "HostKeyAlias=equinox-comma3", "-o", "StrictHostKeyChecking=accept-new", "-o", "UserKnownHostsFile=" + known, f"{USER}@{host}"]


def _hello(host, known):
  try:
    r = subprocess.run([*ssh(host, known), ASK], stdin=subprocess.DEVNULL, capture_output=True, timeout=25, check=False, creationflags=NO_WINDOW)
  except (OSError, subprocess.TimeoutExpired):
    return None, ""
  lines = r.stdout.decode("utf8", "replace").split("\n")
  if r.returncode == 0 and lines[0].startswith("comma"):
    return {"host": host, "driving": lines[1].strip() == "1"}, ""
  return None, r.stderr.decode("utf8", "replace")


def ask(host):
  """{host, driving} when the comma 3 is at this address, else None."""
  if not _open(host, 2.):
    return None
  if os.path.exists(KNOWN):
    found, error = _hello(host, KNOWN)
    if "IDENTIFICATION HAS CHANGED" in error:
      raise DeviceError(f"{host}의 기기는 전에 연결한 콤마3와 신원 키가 다릅니다. 콤마3를 새로 설치했다면 {KNOWN} 파일을 지우고 다시 확인하세요.")
    return found
  # not met yet: only a device that turns out to be the comma 3 is remembered, not whatever else answers here
  os.makedirs(CACHE, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=CACHE, ignore_cleanup_errors=True) as folder:
    known = os.path.join(folder, "known_hosts")
    found, _ = _hello(host, known)
    if found and os.path.exists(known):
      os.replace(known, KNOWN)
    return found


def _open(host, wait):
  try:
    with socket.create_connection((host, 22), wait):
      return True
  except OSError:
    return False


def neighbours():
  """Every other address of the private networks this PC is in; of a large network only the 256 around this PC."""
  script = "Get-NetIPAddress -AddressFamily IPv4 | ForEach-Object { $_.IPAddress + '/' + $_.PrefixLength }"
  try:
    text = subprocess.run(["powershell", "-NoProfile", "-Command", script], stdin=subprocess.DEVNULL, capture_output=True, timeout=30, check=False,
                          creationflags=NO_WINDOW).stdout.decode("ascii", "replace")
  except (OSError, subprocess.TimeoutExpired):
    return []
  out = []
  for word in text.split():
    try:
      me = ipaddress.ip_interface(word)
    except ValueError:
      continue
    if me.ip.is_private and not me.ip.is_loopback and not me.ip.is_link_local:
      net = me.network if me.network.prefixlen >= 24 else ipaddress.ip_network(f"{me.ip}/24", strict=False)
      out += [str(h) for h in net.hosts() if h != me.ip]
  return list(dict.fromkeys(out))


_finding = threading.Lock()


def find(search=True):
  """{host, driving} or None. search=False only tries the addresses it had before."""
  with _finding:                  # the button and a fix on its way to the car may look at the same time
    return _find(search)


def _find(search):
  try:
    with open(SAVED, encoding="utf8") as f:
      last = json.load(f)["host"]
  except (OSError, ValueError, KeyError, TypeError):
    last = None
  tried = [h for h in dict.fromkeys((last, HOME)) if h]
  found, problem = None, None
  for host in tried:
    try:
      found = ask(host)
    except DeviceError as e:       # someone else has that address now
      problem = e
    if found:
      break
  if not found and search:
    hosts = [h for h in neighbours() if h not in tried]
    with ThreadPoolExecutor(64) as pool:
      answered = [h for h, ok in zip(hosts, pool.map(lambda h: _open(h, 1.5), hosts), strict=True) if ok]
    for host in answered:
      try:
        found = ask(host)
      except DeviceError as e:
        problem = e
      if found:
        break
  if not found:
    if problem and search:
      raise problem
    return None
  if found["host"] != last:
    with open(SAVED + ".tmp", "w", encoding="utf8") as f:
      json.dump({"host": found["host"]}, f)
    os.replace(SAVED + ".tmp", SAVED)
  return found
