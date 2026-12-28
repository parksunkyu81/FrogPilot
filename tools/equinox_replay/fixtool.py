"""The only commands an AI fix may run (fix.py): look at a moment of a drive, run the car's tests, compare the changed code on every drive.

  python fixtool.py look 0000000f 2654 [--back 20] [--forward 5] [--step 1] [--atc]    what the car saw and did, times as in the list of problems
  python fixtool.py test [part of a test file's name ...]                              the car's own tests with the changed code
  python fixtool.py check [start of a route name]                                     every navigation turn: the code before and the changed code
  python fixtool.py rerun 0000004c 1030.6                                             one steering or pedal scene driven again with the changed code
  python fixtool.py memory [start of a route name]                                    the remembered lane changes at the ready places: before and after

EQUINOX_FIX_TREE names the folder with the changed code, EQUINOX_FIX_BASE and EQUINOX_FIX_SCENE_BASE the code ids before the change. Nothing here writes to the logs.
"""
import argparse
import os
import sys

import numpy as np

import carcode
import judge
from config import REPO
from drive import Drive, available

TREE = os.getenv("EQUINOX_FIX_TREE", REPO)
SHOWN = ("v", "v_set", "a", "accel_cmd", "gas", "brake", "wheel", "tq", "pressed", "dc", "c", "lat", "long", "lead", "lead_d", "lead_v", "lb", "rb")


def find(prefix):
  got = [(r, s) for r, s in available().items() if r.startswith(prefix)]
  if len(got) != 1:
    sys.exit(f"{len(got)} drives start with {prefix}")
  return got[0]


def look(a):
  route, segments = find(a.route)
  d = Drive(route, segments)
  times = np.arange(a.t - a.back, a.t + a.forward + 1e-6, max(a.step, .05))
  times = times[(times >= d.t[0]) & (times <= d.t[-1])][:400]
  i = np.clip(np.searchsorted(d.t, times, side="right") - 1, 0, None)
  print(f"{route}  code of that drive: {d.git[:9]}   v km/h, a and accel_cmd m/s2, wheel deg (+ left), tq + left, dc/c = wanted/real curvature (+ right), lead_v m/s")
  alerts, atc = d.text_at("alert", times), d.text_at("atc", times)
  print("     dt " + " ".join(f"{k:>9}" for k in SHOWN) + "  alert")
  last = None
  for k, t in enumerate(times):
    row = [d[c][i[k]] * (3.6 if c == "v" else 1.) for c in SHOWN]
    text = alerts[k].replace("\n", " ") if alerts[k] != last else ""
    last = alerts[k]
    print(f"{t - a.t:7.2f} " + " ".join(f"{x:9.4f}" if c in ("dc", "c") else f"{x:9.2f}" for c, x in zip(SHOWN, row, strict=True)) + "  " + text)
  if not a.atc:
    return
  if not judge.ready(route, segments):
    sys.exit("this drive has no navigation inputs")
  from atc_inputs import Inputs
  from atc_replay import run
  x = Inputs(route, segments)
  r, car = run(x, carcode.load(TREE)), judge.logged(x)
  print("\nATC. signal: 1 left, 2 right. end = why the last signal ended. cap km/h, prompt 1 left 2 right. car = in the drive, new = your code")
  print("     dt  type                 dist_m | signal car new | heading | end car / new                | cap car  new | prompt car new")
  for t in times:
    m, n, p = (max(0, int(np.searchsorted(s, t, side="right")) - 1) for s in (x.model_t, x.nav_t, x.plan_t))
    plan = f"{car.plan[p, 0]:.0f}  {r.plan[p, 0]:.0f}" if len(x.plan_t) else "-"
    print(f"{t - a.t:7.2f}  {r.nav_type[n]:<20} {car.nav[n, 2]:6.0f} |        {car.model[m, 1]:.0f}   {r.model[m, 1]:.0f} | {r.model[m, 2]:7.0f} | "
          f"{str(car.model_end[m]):>13} / {str(r.model_end[m]):<13} | {car.nav[n, 0]:6.1f} {r.nav[n, 0]:6.1f} | {plan}")
  del atc


def check(a):
  base = a.base or os.getenv("EQUINOX_FIX_BASE") or carcode.code_id(carcode.NOW)
  name, errors = judge.run_all(TREE, a.route)
  for e in errors:
    print("ERROR " + e)
  c = judge.compare(base, name, a.route)
  if name == base:
    print("The files that the replay can run are not changed: nothing to compare.")
  print(f"{c['drives']} drives. before {c['count'][0]}  after {c['count'][1]}  signals without a turn {c['ghosts'][0]} -> {c['ghosts'][1]}")
  for q in c["turns"]:
    print(f"{q['kind']:8} {q['route'][:8]} {q['t']:9.1f} {q['side']:5} {q['angle']:4} deg  {q['before']} -> {q['after']}  " + "; ".join(q["words"]))
  if errors:
    sys.exit(1)


def drive_again(a):
  import rerun
  got = rerun.moments_at(a.route, a.t)
  if not got:
    sys.exit("no steering or pedal problem of the list at this time")
  base = os.getenv("EQUINOX_FIX_SCENE_BASE")
  if base:
    rows = [rerun.row(m, base, code) for m, code in zip(got, rerun.run_all([(m, TREE, True) for m in got]), strict=True)]
  else:
    rows = rerun.with_code(got, TREE)
  rerun.show(rows)
  for r in rows:
    s = (rerun.read(r["file"]) or {}).get("series")
    if s:
      print("     dt   km/h      a    cmd  pedal | sideways m/s2 (+ right): car   plan  torque (+ left)")
      for k in range(0, len(s["t"]), 5):
        print(f"{s['t'][k] - a.t:7.2f} {s['kph'][k]:6.1f} {s['a'][k]:6.2f} {s['cmd'][k]:6.2f} {s['pedal'][k]:6.3f} | {s['side'][k]:28.2f} {s['plan'][k]:6.2f} {s['torque'][k]:7.2f}")


def memory(a):
  import lane_monitor
  count, changed, errors = lane_monitor.compare(REPO, TREE, a.route)
  for e in errors:
    print("ERROR " + e)
  print(f"{count} passes of a ready place, {len(changed)} with another answer")
  for route, t, was, now in changed:
    print(f"{route[:8]} {t:9.1f}  {was}  ->  {now}")
  if errors:
    sys.exit(1)


def test(a):
  import cartests
  sys.argv = ["cartests.py", TREE, *a.names]
  sys.exit(cartests.main())


def main():
  sys.stdout.reconfigure(encoding="utf8", errors="replace")
  p = argparse.ArgumentParser()
  s = p.add_subparsers(dest="what", required=True)
  q = s.add_parser("look")
  q.add_argument("route")
  q.add_argument("t", type=float)
  for name, value in (("--back", 20.), ("--forward", 5.), ("--step", 1.)):
    q.add_argument(name, type=float, default=value)
  q.add_argument("--atc", action="store_true")
  q = s.add_parser("test")
  q.add_argument("names", nargs="*")
  q = s.add_parser("check")
  q.add_argument("route", nargs="?", default="")
  q.add_argument("--base", help="code id before the change, when it is not in EQUINOX_FIX_BASE")
  q = s.add_parser("memory")
  q.add_argument("route", nargs="?", default="")
  q = s.add_parser("rerun")
  q.add_argument("route")
  q.add_argument("t", type=float)
  a = p.parse_args()
  {"look": look, "test": test, "check": check, "memory": memory, "rerun": drive_again}[a.what](a)


if __name__ == "__main__":
  main()
