#!/usr/bin/env python3
"""Copy the drives this PC does not have from the comma 3: logs (rlog.zst) and video (qcamera.ts). Reads only; stops if the car is on.
The replay's window does the same with its button (class Sync).

  python sync.py            the video of every segment + the ATC side log
  python sync.py --rlog     the logs, too
"""
import os
import shutil
import subprocess
import sys
import tarfile
import threading
import time

import device
import rating
from config import CACHE, DEVICE_LOGS, RLOGS, SEGMENT_RE, VIDEO_DIR, local_rlogs, local_videos

LOG, VIDEO = "rlog.zst", "qcamera.ts"
DEST = {LOG: os.path.join(RLOGS, "device"), VIDEO: VIDEO_DIR}
BATCH = 120e6      # [bytes] one connection
RETRIES = 6        # batches in a row that brought nothing, 10 s apart
WAIT = 10.
SPARE = 3e9        # [bytes] left free on the disk
DRIVING = 9        # exit code


class Stopped(Exception):
  pass


def route_of(seg):
  return seg.rsplit("--", 1)[0]


def _order(seg):
  route, n = seg.rsplit("--", 1)
  return -int(route[:8], 16), route, int(n)


def remote(host, cmd, timeout=60):
  return subprocess.run([*device.ssh(host), cmd], stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout, check=True, creationflags=device.NO_WINDOW).stdout


def on_device(host, names=(LOG, VIDEO)):
  """{segment: {file name: size}}, the newest drive first."""
  out = {}
  text = remote(host, f"cd {DEVICE_LOGS} && stat -c '%s %n' {' '.join('*/' + n for n in names)} 2>/dev/null; true").decode("utf8", "replace")
  for line in text.splitlines():
    size, _, path = line.partition(" ")
    seg, _, name = path.partition("/")
    if SEGMENT_RE.fullmatch(seg) and name in names and int(size) > 0:
      out.setdefault(seg, {})[name] = int(size)
  return {s: out[s] for s in sorted(out, key=_order)}


def missing(there):
  """[(segment, file name, size)] of what is not on this PC, or cut short here."""
  here = {LOG: local_rlogs(), VIDEO: local_videos()}
  size = lambda name, seg: os.path.getsize(here[name][seg]) if seg in here[name] else -1
  return [(seg, name, n) for seg, files in there.items() for name, n in files.items() if size(name, seg) < n]


def batches(files):
  """One drive at a time, so that a drive can be watched as soon as it is here."""
  out, route, total = [], None, 0
  for f in files:
    if route_of(f[0]) != route or total + f[2] > BATCH:
      out.append([])
      route, total = route_of(f[0]), 0
    out[-1].append(f)
    total += f[2]
  return out


def forget(segments):
  """What was worked out from a file that was cut short."""
  import atc_inputs
  import ingest
  for seg in segments:
    for path in (ingest.seg_path(seg), atc_inputs.path(seg), *(os.path.join(ingest.MP4_DIR, seg + e) for e in (".json", ".mp4"))):
      try:
        os.remove(path)
      except OSError:
        pass


class Sync:
  """Looks what is new on the comma 3 and brings it here, in a thread of its own. state is what the window shows."""
  def __init__(self, arrived=lambda replaced: None, rated=lambda: None):
    self.arrived = arrived          # called when a drive is complete, with the segments that had been here in part
    self.rated = rated              # called when the driver has rated a drive, or changed a rating
    self.state = {"step": "idle", "host": None, "driving": False, "error": None, "note": None, "checked": None,
                  "on_device": 0, "drives": 0, "segments": 0, "bytes": 0, "sizes": [], "done": 0, "total": 0, "speed": 0, "drive": 0, "drive_count": 0}
    self.files = []
    self.lock = threading.Lock()
    self.stopping = threading.Event()
    self.process = None

  # *** what is new ***

  def check(self, search=True, names=(LOG, VIDEO)):
    """search=False is the quiet look: only at the known addresses, and it leaves no error behind."""
    if not self.lock.acquire(timeout=60 if search else 0):       # the owner's look waits for a quiet one to end
      return False
    try:
      if search:
        self.stopping.clear()
        self.state.update(step="checking", error=None, note=None)
      self._check(search, names)
    except (OSError, subprocess.SubprocessError):
      self.state["host"] = None
      if search:
        self.state["error"] = "콤마3와 연결이 끊겼습니다. 다시 확인해 주세요."
    except device.DeviceError as e:
      self.state["host"] = None
      if search:
        self.state["error"] = str(e)
    finally:
      self.state["step"] = "idle"
      self.lock.release()
    return True

  def _check(self, search, names=(LOG, VIDEO)):
    found = device.find(search)
    if not found:
      self.state["host"] = None
      if search:
        self.state["error"] = "콤마3를 찾지 못했습니다. 콤마3가 켜져 있고 이 PC와 같은 와이파이(또는 핫스팟)에 있는지 확인해 주세요."
      return
    # At every look: a drive can be rated, or rated anew, after its logs were copied
    if not found["driving"] and rating.fetch(found["host"]):
      self.rated()
    there = on_device(found["host"], names)
    self.files = missing(there)
    sizes = {}
    for seg, _, n in self.files:
      sizes[route_of(seg)] = sizes.get(route_of(seg), 0) + n
    self.state.update(host=found["host"], driving=found["driving"], checked=time.time(), error=None, drives=len(sizes), sizes=list(sizes.values()),
                      segments=len({f[0] for f in self.files}), bytes=sum(sizes.values()), on_device=len({route_of(s) for s in there}))

  # *** copying ***

  def run(self, count=None, names=(LOG, VIDEO)):
    """Brings the newest count drives that are not all here (None: all of them)."""
    if not self.lock.acquire(timeout=60):
      return False
    self.stopping.clear()
    self.state.update(step="checking", error=None, note=None, done=0, total=0, speed=0, drive=0, drive_count=0)
    try:
      self._check(True, names)
      if self.state["host"]:
        self._copy(count)
    except Stopped:
      self.state["note"] = "멈췄습니다. 받은 것은 남아 있고, 다시 누르면 이어서 받습니다."
    except device.DeviceError as e:
      self.state["error"] = str(e)
    except (OSError, subprocess.SubprocessError) as e:
      self.state["error"] = f"받다가 멈췄습니다: {e!r}"[:300]
    finally:
      self.state["step"] = "idle"
      self.lock.release()
    return True

  def _copy(self, count):
    routes = list(dict.fromkeys(route_of(f[0]) for f in self.files))[:count]
    files = [f for f in self.files if route_of(f[0]) in routes]
    host, total = self.state["host"], sum(f[2] for f in files)
    if self.state["driving"]:
      raise device.DeviceError("주행 중입니다. 시동을 끈 뒤에 받을 수 있습니다.")
    if not files:
      self.state["note"] = "이 PC에 모두 있습니다."
      return
    os.makedirs(RLOGS, exist_ok=True)
    if shutil.disk_usage(RLOGS).free < total * 2 + SPARE:          # the replay's own data takes nearly as much
      raise device.DeviceError(f"디스크에 자리가 모자랍니다. {total * 2 / 1e9 + SPARE / 1e9:.0f}GB가 필요합니다.")
    self.state.update(step="copying", total=total, drive_count=len(routes))
    self.recent = [(time.monotonic(), 0)]
    here = {LOG: local_rlogs(), VIDEO: local_videos()}
    work = batches(files)
    try:
      self._batches(host, routes, work, total, here)
    except (Stopped, device.DeviceError):
      self._check(False)
      raise
    side_log(host)
    self._check(False)
    self.state["note"] = f"주행 {len(routes)}개를 받았습니다."

  def _batches(self, host, routes, work, total, here):
    replaced, some = set(), False
    for i, batch in enumerate(work):
      route = route_of(batch[0][0])
      self.state["drive"] = routes.index(route) + 1
      failed = 0
      while batch:
        try:
          got = self._fetch(host, batch)
        except (Stopped, device.DeviceError):
          if some:
            self.arrived(replaced)          # what is here of this drive can be watched, too
          raise
        some |= bool(got)
        replaced |= {seg for seg, name in got if seg in here[name]}
        before, batch = len(batch), [f for f in batch if (f[0], f[1]) not in got]
        self._progress(sum(f[2] for f in batch) + sum(f[2] for b in work[i + 1:] for f in b), total)
        if not batch:
          break
        failed = 0 if len(batch) < before else failed + 1
        if failed == RETRIES:
          raise device.DeviceError("콤마3가 응답하지 않아 멈췄습니다. 받은 것은 남아 있고, 다시 누르면 이어서 받습니다.")
        if self.stopping.wait(WAIT):
          raise Stopped
      if i + 1 == len(work) or route_of(work[i + 1][0][0]) != route:
        self.arrived(replaced)
        replaced, some = set(), False

  def _progress(self, left, total):
    self.state["done"] = total - left

  def _count(self, n):
    self.state["done"] += n
    now = time.monotonic()
    if now - self.recent[-1][0] > .5:
      self.recent = [*self.recent[-20:], (now, self.state["done"])]
      (t0, n0), (t1, n1) = self.recent[0], self.recent[-1]
      self.state["speed"] = max(0, round((n1 - n0) / (t1 - t0)))

  def _fetch(self, host, files):
    """One tar stream. Each file is written under a temporary name, so a broken link never leaves half a file. Returns what arrived."""
    if self.stopping.is_set():
      raise Stopped
    want, got = {f"{seg}/{name}": (seg, name, n) for seg, name, n in files}, set()
    cmd = f'[ "$(cat /data/params/d/IsOnroad 2>/dev/null)" = 1 ] && exit {DRIVING}; cd {DEVICE_LOGS} && nice -n 19 tar cf - {" ".join(want)}'
    proc = self.process = subprocess.Popen([*device.ssh(host), cmd], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                           creationflags=device.NO_WINDOW)
    try:
      with tarfile.open(fileobj=proc.stdout, mode="r|") as tar:
        for member in tar:
          if not member.isfile() or member.name not in want:
            continue
          seg, name, _ = want[member.name]
          folder = os.path.join(DEST[name], seg)
          os.makedirs(folder, exist_ok=True)
          path, size = os.path.join(folder, name), 0
          with open(path + ".part", "wb") as f:
            src = tar.extractfile(member)
            while chunk := src.read(1 << 18):
              size += f.write(chunk)
              self._count(len(chunk))
              if self.stopping.is_set():
                raise Stopped
          if size == member.size:
            os.replace(path + ".part", path)
            got.add((seg, name))
      # tar pads its end: read it all, or ssh waits for ever to hand it over
      while proc.stdout.read(1 << 16):
        pass
      proc.wait(timeout=20)
    except (tarfile.TarError, subprocess.TimeoutExpired):
      pass                      # the link broke: what is missing is asked for again
    finally:
      try:
        code = proc.wait(timeout=1)
      except subprocess.TimeoutExpired:
        code = None
        proc.kill()
      proc.stdout.close()
      self.process = None
    if self.stopping.is_set():
      raise Stopped
    if code == DRIVING:
      raise device.DeviceError("시동이 켜져서 멈췄습니다. 받은 것은 남아 있고, 정차한 뒤 다시 누르면 이어서 받습니다.")
    return got

  def stop(self):
    self.stopping.set()
    proc = self.process
    if proc is not None:
      proc.kill()


def side_log(host):
  """The ATC side log. The comma 3 rotates these files: one copy per day copied is kept."""
  folder = os.path.join(RLOGS, "atc_log")
  os.makedirs(folder, exist_ok=True)
  for name in ("auto_turn.jsonl.1", "auto_turn.jsonl"):
    try:
      data = remote(host, f"cat /data/log/equinox/{name}", 120)
    except (OSError, subprocess.SubprocessError):
      continue
    with open(os.path.join(folder, time.strftime("%Y-%m-%d_") + name), "wb") as f:
      f.write(data)


def main():
  os.makedirs(CACHE, exist_ok=True)
  sync = Sync(forget)
  names = (LOG, VIDEO) if "--rlog" in sys.argv else (VIDEO,)
  worker = threading.Thread(target=sync.run, kwargs={"names": names}, daemon=True)
  worker.start()
  s, shown = sync.state, 0.
  try:
    while worker.is_alive():
      worker.join(1.)
      if s["step"] == "copying" and time.monotonic() - shown > 5:
        shown = time.monotonic()
        print(f"  drive {s['drive']}/{s['drive_count']}  {s['done'] / 1e6:.0f}/{s['total'] / 1e6:.0f} MB  {s['speed'] / 1e6:.1f} MB/s", flush=True)
  except KeyboardInterrupt:
    sync.stop()
    worker.join(10)
  print(s["error"] or s["note"])
  return 1 if s["error"] else 0


if __name__ == "__main__":
  sys.exit(main())
