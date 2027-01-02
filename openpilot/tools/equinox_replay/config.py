"""Where things are on this PC. Every path can be set with an environment variable (the laptop keeps its logs elsewhere)."""
import glob
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))          # openpilot/tools/equinox_replay


def _base():
  """The home PC keeps everything in D:/OPENPILOT. A PC without it (the laptop) uses the folder the repo is in: its .ssh is there, too."""
  home = "D:/OPENPILOT"
  return home if os.path.isdir(home) else os.path.dirname(REPO).replace("\\", "/")


BASE = os.getenv("EQUINOX_BASE") or _base()
RLOGS = os.getenv("EQUINOX_RLOGS", BASE + "/rlogs")
VIDEO_DIR = os.path.join(RLOGS, "qcam")
CACHE = os.getenv("EQUINOX_REPLAY_CACHE", BASE + "/replay_cache_1.0")       # equinox-custom has the same tool: each keeps its own results

DEVICE = os.getenv("EQUINOX_DEVICE", "comma@172.30.1.5")
SSH_KEY = os.getenv("EQUINOX_SSH_KEY", BASE + "/.ssh/id_rsa")
DEVICE_LOGS = "/data/media/0/realdata"

# comma 3 segments: 0000004c--f6b74c3d9a--13. The older EON logs have dates instead and another schema.
SEGMENT_RE = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}--\d{1,4}")
ROUTE_RE = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}")


def _largest(pattern):
  out = {}
  for path in glob.glob(pattern):
    seg = os.path.basename(os.path.dirname(path))
    if SEGMENT_RE.fullmatch(seg) and (seg not in out or os.path.getsize(path) > os.path.getsize(out[seg])):
      out[seg] = path
  return out


def local_rlogs():
  """{segment: path}. The same segment can be in several day folders: the largest file wins (a copy may be cut short)."""
  return _largest(RLOGS + "/*/*/rlog.zst")


def local_videos():
  return {**_largest(RLOGS + "/*/qcam/*/qcamera.ts"), **_largest(VIDEO_DIR + "/*/qcamera.ts")}


def routes(segments):
  """{route: [segment numbers in order]}"""
  out = {}
  for seg in segments:
    route, n = seg.rsplit("--", 1)
    out.setdefault(route, []).append(int(n))
  return {r: sorted(n) for r, n in sorted(out.items())}
