"""A whole drive put together from its cached segments."""
import json
import os
import time

import numpy as np

import ingest
from config import routes

COL = {c: i for i, c in enumerate(ingest.COLUMNS)}
CLOCK_SET = 1767193200.       # 2026-01-01: an earlier date is a clock that was not set yet
GAP = 0.1     # [s] a longer step in time is a missing segment


def available():
  """{route: [segments in the cache]}"""
  if not os.path.isdir(ingest.SEG_DIR):
    return {}
  return routes(f[:-4] for f in os.listdir(ingest.SEG_DIR) if f.endswith(".npz") and f.count(".") == 1)


class Drive:
  def __init__(self, route, segments):
    self.route = route
    self.segments = []      # number, start and end time of each segment that could be read
    t, m, texts, gps = [], [], [], []
    self.params, self.git, self.wall, self.errors = {}, "", None, []
    for n in segments:
      with np.load(ingest.seg_path(f"{route}--{n}")) as z:
        if "empty" in z:
          continue
        st = z["t"]
        t.append(st)
        m.append(z["m"])
        gps.append(z["gps"])
        texts += json.loads(str(z["texts"]))
        meta = json.loads(str(z["meta"]))
      self.segments.append((n, float(st[0]), float(st[-1])))
      self.params.update(meta["params"])
      self.git = meta["git"] or self.git
      if meta["wall"] is not None and meta["wall"] + float(st[0]) > CLOCK_SET:
        self.wall = meta["wall"]      # the last segment's: the comma 3 starts with an old date until it gets the time
      if meta["error"]:
        self.errors.append(n)
    self.ok = bool(t)
    if not self.ok:
      return
    self.t = np.concatenate(t)
    self.m = np.vstack(m)
    self.gps = np.vstack(gps)
    self.texts = sorted(texts, key=lambda x: x[0])
    step = np.diff(self.t, prepend=self.t[0])
    self.gap = step > GAP
    self.dt = np.where(self.gap, 0., np.clip(step, 0., GAP))
    self.dist = np.cumsum(self["v"] * self.dt)

  def __getitem__(self, name):
    return self.m[:, COL[name]]

  @property
  def km(self):
    return float(self.dist[-1]) / 1e3

  @property
  def start(self):
    """Local wall time of the first sample, or None when the log never had a fix or a clock."""
    return None if self.wall is None else self.wall + float(self.t[0])

  def label(self):
    return time.strftime("%Y-%m-%d %H:%M", time.localtime(self.start)) if self.start else self.route[:8]

  def text_at(self, kind, t):
    """The value of one text channel at each time in t."""
    s = [(x[0], x[2]) for x in self.texts if x[1] == kind]
    if not s:
      return [""] * len(t)
    i = np.searchsorted([x[0] for x in s], t, side="right") - 1
    return [s[j][1] if j >= 0 else "" for j in i]
