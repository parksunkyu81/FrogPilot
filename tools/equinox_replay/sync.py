#!/usr/bin/env python3
"""Copy drive video (and, with --rlog, missing logs) from the comma 3 to this PC. Reads only; stops if the car is on.

  python sync.py            qcamera.ts of every segment + the ATC side log
  python sync.py --rlog     the RLOGs this PC does not have, too
"""
import os
import re
import subprocess
import sys
import tarfile
import time

from config import DEVICE, DEVICE_LOGS, RLOGS, SEGMENT_RE, SSH_KEY, VIDEO_DIR, local_rlogs

BATCH = 20
RETRIES = 6        # batches in a row that brought nothing, 10 s apart
SSH = ["ssh", "-i", SSH_KEY, "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3", DEVICE]


def remote(cmd):
  return subprocess.run([*SSH, cmd], capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60, check=True).stdout


def parked():
  return remote("cat /data/params/d/IsOnroad 2>/dev/null || echo 0").strip() != "1"


def device_files(name):
  """{segment: size} for one file name, newest first."""
  out = {}
  for line in remote(f"cd {DEVICE_LOGS} && stat -c '%s %n' */{name}").splitlines():
    size, path = line.split(" ", 1)
    seg = path.split("/")[0]
    if SEGMENT_RE.fullmatch(seg):
      out[seg] = int(size)
  return dict(sorted(out.items(), key=lambda x: (x[0].rsplit("--", 1)[0], int(x[0].rsplit("--", 1)[1])), reverse=True))


def fetch(segments, name, dest):
  """One tar stream per batch. Each file is written under a temporary name, so a broken link never leaves half a file."""
  proc = subprocess.Popen([*SSH, f"cd {DEVICE_LOGS} && tar cf - {' '.join(f'{s}/{name}' for s in segments)}"],
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)
  try:
    with tarfile.open(fileobj=proc.stdout, mode="r|") as tar:
      for member in tar:
        seg, _, base = member.name.partition("/")
        if not member.isfile() or base != name or not SEGMENT_RE.fullmatch(seg):
          continue
        folder = os.path.join(dest, seg)
        os.makedirs(folder, exist_ok=True)
        tmp = os.path.join(folder, name + ".part")
        size = 0
        with open(tmp, "wb") as f:
          src = tar.extractfile(member)
          while chunk := src.read(1 << 20):
            size += f.write(chunk)
        if size == member.size:
          os.replace(tmp, os.path.join(folder, name))
    # tar pads its end: read it all, or ssh waits for ever to hand it over
    while proc.stdout.read(1 << 16):
      pass
    proc.wait(timeout=20)
  finally:
    proc.kill()


def sync(name, dest, have):
  files = device_files(name)
  first, start, failed = None, time.monotonic(), 0
  while want := [s for s, size in files.items() if not have(s, size)]:
    left = sum(files[s] for s in want)
    if first is None:
      first = left
      print(f"{name}: {len(files)} on the comma 3, {len(want)} to copy ({left / 1e6:.0f} MB)", flush=True)
    try:
      if not parked():
        sys.exit("The car is on: stopped. Run it again when parked; finished files are kept.")
      fetch(want[:BATCH], name, dest)
      problem = "nothing arrived"
    except (subprocess.SubprocessError, tarfile.TarError, OSError) as e:
      problem = type(e).__name__
    now = sum(files[s] for s in want if not have(s, files[s]))
    if now < left:
      failed = 0
      print(f"  {(first - now) / 1e6:.0f}/{first / 1e6:.0f} MB  {(first - now) / 1e6 / (time.monotonic() - start):.1f} MB/s", flush=True)
      continue
    failed += 1
    if failed == RETRIES:
      sys.exit(f"The comma 3 stopped answering ({problem}). Finished files are kept: run it again when it is back.")
    time.sleep(10)


def main():
  if not parked():
    sys.exit("The car is on: nothing copied.")

  def have_video(seg, size):
    path = os.path.join(VIDEO_DIR, seg, "qcamera.ts")
    return os.path.exists(path) and os.path.getsize(path) == size

  sync("qcamera.ts", VIDEO_DIR, have_video)

  os.makedirs(os.path.join(RLOGS, "atc_log"), exist_ok=True)
  for name in ("auto_turn.jsonl.1", "auto_turn.jsonl"):
    data = subprocess.run([*SSH, f"cat /data/log/equinox/{name}"], capture_output=True, timeout=120, check=False)
    if data.returncode == 0:
      # the comma 3 rotates these files: keep one copy per day copied
      with open(os.path.join(RLOGS, "atc_log", time.strftime("%Y-%m-%d_") + name), "wb") as f:
        f.write(data.stdout)

  local = local_rlogs()
  missing = [s for s in device_files("rlog.zst") if s not in local]
  print(f"rlog.zst: {len(missing)} on the comma 3 are not on this PC", flush=True)
  if missing and "--rlog" in sys.argv:
    sync("rlog.zst", os.path.join(RLOGS, "device"), lambda s, size: s in local)


if __name__ == "__main__":
  try:
    main()
  except (subprocess.SubprocessError, tarfile.TarError, OSError) as e:
    sys.exit(f"The comma 3 stopped answering ({type(e).__name__}). Finished files are kept: run it again when it is back.")
