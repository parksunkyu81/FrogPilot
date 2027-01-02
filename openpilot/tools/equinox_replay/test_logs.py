"""python test_logs.py: a log of the old branch and one of 1.0 give the same (logs.py). No logs from the car."""
import json

import logs


def old_log():
  event = logs.old_schemas()["log"].Event
  out = []

  def add(name, **values):
    e = event.new_message(**{name: values})
    e.logMonoTime, e.valid = len(out) + 1, True
    out.append(e.to_bytes())
  add("initData", version="0.9.8")
  add("carState", vEgo=12.5)
  add("frogpilotPlan", redLight=True, desiredFollowDistance=31, equinoxSpeedCapKph=50., lateralCheck=True)
  add("frogpilotCarState", pauseLongitudinal=True, alwaysOnLateralAllowed=True, alwaysOnLateralEnabled=False)
  add("frogpilotModelV2", equinoxTurnLatched=2)
  add("frogpilotProcessState", frogpilotToggles=json.dumps({"equinox_lens_offset": -.05, "equinox_lane_centre": 1}))
  add("equinoxNavi", xDistToTurn=120.)
  return b"".join(out)


def new_log():
  event = logs.schemas()["log"].Event
  out = []

  def add(name, **values):
    e = event.new_message(**{name: values})
    e.logMonoTime, e.valid = len(out) + 1, True
    out.append(e.to_bytes())
  add("initData", version="1.0.0")
  add("carState", vEgo=12.5)
  add("equinoxPlan", equinoxRedLight=True, equinoxDesiredGap=31, equinoxSpeedCapKph=50.)
  add("equinoxCarState", equinoxMainPaused=True, equinoxLateralAllowed=True)
  add("equinoxModel", equinoxTurnLatched=2)
  add("frogpilotToggles", toggles=json.dumps({"equinox_lens_offset": -5., "equinox_lane_centre": 1}))
  add("equinoxNavi", xDistToTurn=120.)
  return b"".join(out)


def seen(raw):
  found = {w: getattr(e, w) for w, e in logs.read(raw)}
  plan, car = found["equinoxPlan"], found["equinoxCarState"]
  return (found["carState"].vEgo, plan.equinoxRedLight, plan.equinoxDesiredGap, plan.equinoxSpeedCapKph, car.equinoxMainPaused, car.equinoxLateralAllowed,
          car.equinoxLateralActive, found["equinoxModel"].equinoxTurnLatched, found["equinoxNavi"].xDistToTurn, json.loads(found["frogpilotToggles"].toggles))


def test_which_branch_it_is():
  assert logs.is_old(old_log()) and not logs.is_old(new_log())


def test_both_give_the_same():
  assert seen(old_log()) == seen(new_log())


def test_a_field_only_the_old_branch_had():
  plan = lambda raw: next(e.equinoxPlan for w, e in logs.read(raw) if w == "equinoxPlan")
  assert plan(old_log()).lateralCheck is True and not hasattr(plan(new_log()), "lateralCheck")


def test_the_order_and_the_times_stay():
  for raw in (old_log(), new_log()):
    times = [e.logMonoTime for _, e in logs.read(raw)]
    assert times == sorted(times) and len(set(times)) == 7


if __name__ == "__main__":
  for name, f in list(globals().items()):
    if name.startswith("test_"):
      f()
      print("ok", name)
