"""The raw CAN out of a log, fast: numpy finds the messages in the bytes instead of capnp handing them over one by one (about 10 times quicker).

It relies on how capnp lays out Event and CanData (cereal/log.capnp): a stream of messages whose root struct starts with
logMonoTime; a CanData is one data word (address u32, busTime u16, src u8) and one pointer to its bytes.
A message of several segments (rare, long ones) is left to capnp.
"""
import numpy as np

import ingest

BYTES = 2          # the element size a capnp list pointer gives for Data


def _can_kind():
  """The number that says 'can' in an Event, and where it is."""
  field = ingest.schema().Event.schema.node.struct
  return field.discriminantOffset, next(f.discriminantValue for f in field.fields if f.name == "can")


def read(path, addresses, bus=0):
  """(t [s], address, data: n x 8 bytes, zeros after the end, length), in the order of the log. A log that was cut off gives what is there."""
  import zstandard
  with open(path, "rb") as f:
    raw = zstandard.ZstdDecompressor().stream_reader(f).read()
  raw = raw[:len(raw) & ~7]
  w = np.frombuffer(raw, "<u8")
  view = memoryview(raw)                               # a number at a time is quicker from here than from numpy
  word, half, short = view.cast("Q"), view.cast("I"), view.cast("H")
  offset, kind = _can_kind()
  starts, times, long, at, end = [], [], [], 0, len(w)
  while at < end:                                      # event by event
    segments = half[2 * at] + 1
    head = segments // 2 + 1                           # words: the number of segments and their sizes
    if at + head >= end:
      break
    body = at + head + (half[2 * at + 1] if segments == 1 else sum(half[2 * at + 1:2 * at + 1 + segments]))
    if body > end:                                     # cut off
      break
    root = at + head + 1 + (half[2 * (at + head)] >> 2)       # the struct the root pointer points to
    if short[4 * root + offset] == kind:
      if segments == 1:
        starts.append(at)
        times.append(word[root])
      else:
        long.append((at, body))
    starts.append(body)                                # what comes after a can event is none, until the next one
    times.append(0)
    at = body
  starts, times = np.array(starts, "i8"), np.array(times, "u8")
  low = np.frombuffer(raw, "<u4")[:-2:2]
  wanted = np.zeros(0x801, bool)                       # 11 bit addresses; the last place is for everything above
  wanted[list(addresses)] = True
  found = np.flatnonzero((low < 0x800) & (np.frombuffer(raw, "<u2")[3:-4:4] == bus))
  found = found[wanted[low[found]]]
  pointer = w[found + 1]
  length = (pointer >> np.uint64(35)).astype("i8")
  good = ((pointer & np.uint64(3)) == 1) & ((pointer >> np.uint64(32) & np.uint64(7)) == BYTES) & (length > 0) & (length <= 8)
  found, pointer, length = found[good], pointer[good], length[good]
  place = np.searchsorted(starts, found, "right") - 1
  data_at = found + 2 + (pointer & np.uint64(0xFFFFFFFF)).astype("u4").astype("i4").astype("i8") // 4
  good = (place >= 0) & (data_at > 0) & (data_at < end)
  found, length, place, data_at = found[good], length[good], place[good], data_at[good]
  good = times[place] > 0
  found, length, place, data_at = found[good], length[good], place[good], data_at[good]
  data = w[data_at].copy().view("u1").reshape(-1, 8)
  data[np.arange(8) >= length[:, None]] = 0
  out = times[place] * 1e-9, low[found], data, length
  if long:
    rows = []
    for at, body in long:
      with ingest.schema().Event.from_bytes(raw[8 * at:8 * body]) as e:
        rows += [(at, e.logMonoTime * 1e-9, m.address, list(m.dat.ljust(8, b"\0")), len(m.dat)) for m in e.can if m.src == bus and m.address in addresses and len(m.dat) <= 8]
    if rows:
      order = np.argsort(np.r_[found, [q[0] for q in rows]], kind="stable")
      out = tuple(np.concatenate([a, np.array([q[i] for q in rows], a.dtype)])[order] for i, a in enumerate(out, 1))
  return out
