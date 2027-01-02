"""Equinox custom: turns the memories On and back to Log Only by itself (docs/equinox/auto_switch_design.md).

  places  equinox_brake_places.py, EquinoxBrakePlaces    where the driver brakes, a cue for engine braking
  turns   equinox_turn_memory.py, EquinoxTurnMemory      where the car begins its navigation turns
  cameras equinox_camera_memory.py, EquinoxCameraMemory  the speed cameras, for when the phone tells none

The settings have a fourth value, Auto. With it the memory only writes down what it would have done until enough of that was right on new
drives; then it is used. While it is used, the times the driver undid it are counted, and too many of them end it again. Off, Log Only and
On are the driver's own choice: nothing here changes them.

Changes come only with the ignition off, so they count from the next drive, and that drive begins with a notice (tell).

Every line the memories log carries gen, a number that goes up with each change here. So only what happened since the last change counts. The
time would not do: the comma 3 starts many drives with a clock of July 2025.

/data/log/equinox/auto_switch.json holds {places: {...}, turns: {...}, cameras: {...}, lines: [[name, text, state]]}; lines is what the screens show.

On openpilot 1.0 only places is there yet. What the file holds of the other two is kept as it is, for equinox-custom on the same device.

It runs as a thread of frogpilotd: openpilot refuses to engage while a managed process that should run does not. If the thread stops,
everything stays as it was last decided; without the file, Auto is Log Only.
"""
import json
import os
import time

LOG_DIR = os.getenv("EQUINOX_LOG_DIR", "/data/log/equinox")
STATE = "auto_switch.json"

OFF, LOG, ON, AUTO = range(4)      # the settings
FEATURES = ("places", "turns", "cameras")
PARAMS = {"places": "EquinoxBrakePlaces", "turns": "EquinoxTurnMemory", "cameras": "EquinoxCameraMemory"}
LOGS = {"places": "brake_places.jsonl", "turns": "turn_memory.jsonl", "cameras": "camera_memory.jsonl"}
NAMES = {"places": "감속하는 곳 기억", "turns": "회전 위치 기억", "cameras": "카메라 위치 기억"}

# *** places: a cue was right when the driver braked within HIT_S ***
# The drives of 2026-12-23..29, each knowing only the drives before: 53 % of 229 cues were right. On known roads where the memory did not expect
# a brake, though the driving model saw some chance, the driver braked in 31 % (197 times). A memory that knows nothing would show no
# difference between the two, so the difference counts, not the share alone. Both are logged on the same drives. By these limits it would have
# been switched on after 7-12 drives with cues; one that knows nothing in 8 % of 60-drive runs (16 % with .15 more).
HIT_S = 8.
PLACES_CUES, PLACES_OTHERS = 60, 40        # so many of each are needed, the newest count. About 8 cues a drive
PLACES_SHARE, PLACES_MORE = .45, .20
# Gas within UNDO_S of the pedal being held down. Engine braking as it was: 4 of 109, never more than 2 of 10 in a row
UNDO_S = 4.
PLACES_HELD, PLACES_UNDONE = 15, 5

# *** turns: the turn signal's start, so many metres before the car turns, is right within SIGNAL_M ***
# 63 turns at known corners with the blinker and the steering on, 2026-12-17..29: 36 were right without the memory, 53 would have been with
# it. That is worked out in Log Only (equinox_turn_memory._signal_of); with the memory really On in the replay 58 of 62 came out the same, and
# the others less well, so it has to be better by more than those. How near the remembered place was would tell little: the
# navigation's point alone is within 8 m at 75 % of the known corners, too.
SIGNAL_M = 10., 40.
TURNS_MADE = 15
TURNS_SHARE, TURNS_BETTER = .7, 3          # and so many more right with it than without
TURNS_ACTED, TURNS_UNDONE = 10, 3          # of the turns it started: the driver pushed the car back, or there was no turn. Replay: 1 of 25
TURNS_SHARE_ON = .5                        # used, fewer right than this end it, too

# *** cameras: a remembered camera ahead is right when the phone, working, shows one with the same limit at the same place ***
# The drives of 2026-12-20..31, each knowing only the drives before: 62 of 71 were right. At the other 9 the car turned off before the camera,
# which the phone knew from its route. Never another limit, never a camera passed that the phone did not show. With the remembered places
# moved 300 m 1 of 49 was right, moved 150 m 5 of 70. The fewest right of 12 in a row were 7.
# The same is counted in Log Only and On: it needs the phone to work, and then the memory is not used.
CAMERAS_SEEN = 12
CAMERAS_SHARE, CAMERAS_SHARE_ON = .75, .5  # to begin; used, fewer right than this end it
CAMERAS_WRONG, CAMERAS_WRONG_ON = 1, 3     # of those another limit, or passed and not there: at most so many to begin; so many end it

AGAIN = 2                  # after it was ended once, so many times as much is asked for
ENDED_MAX = 2              # ended so often it stays Log Only, until the setting is touched

SETTLE_S = 3.              # after the ignition: the last lines of the drive
TOLD_S = 20.               # the notice was up by then
TELL_AT_S = 8.             # into the drive, after the start-up alert


# *** what the logs say ***

def parse(lines, gen):
  out = []
  for line in lines:
    try:
      e = json.loads(line)
      if e["gen"] == gen:
        out.append(e)
    except (ValueError, KeyError, TypeError):      # cut off, or from before this
      continue
  return out


def _hit(e):
  return e["end"] == "brake" and e["after"] <= HIT_S


def count_places(events, on, times=1):
  """{good, bad: cues that were right or not, undone, enough, works, fails}"""
  if on:
    held = [e for e in events if e["mode"] == ON and e.get("held")][-PLACES_HELD:]
    undone = sum(bool(e.get("undo")) for e in held)
    return {"good": len(held) - undone, "bad": 0, "undone": undone, "acted": len(held), "fails": undone >= PLACES_UNDONE}
  events = [e for e in events if e["mode"] == LOG]
  cues, others = [e for e in events if not e.get("other")], [e for e in events if e.get("other")]
  need, need_others = PLACES_CUES * times, PLACES_OTHERS * times
  some, some_others = cues[-need:], others[-need_others:]
  good, share = sum(map(_hit, some)), sum(map(_hit, some_others)) / max(len(some_others), 1)
  enough = len(cues) >= need and len(others) >= need_others
  return {"good": good, "bad": len(some) - good, "undone": 0, "enough": enough, "need": need,
          "works": enough and good >= PLACES_SHARE * need and good / need - share >= PLACES_MORE}


def right(metres):
  return metres is not None and SIGNAL_M[0] <= metres <= SIGNAL_M[1]


def count_turns(events, on, times=1):
  made = [e for e in events if e["event"] == "turn" and e["turns"] and e.get("blink") and e["mode"] == (ON if on else LOG)]
  if on:
    acted = [e for e in events if e["mode"] == ON and (e["event"] == "forgot" or e["event"] == "turn" and e.get("used"))][-TURNS_ACTED:]    # turns it started
    undone = sum(e["event"] == "forgot" for e in acted)
    made = made[-TURNS_MADE:]
    good = sum(right(e["sig"]) for e in made)
    return {"good": good, "bad": len(made) - good, "undone": undone, "acted": len(acted),
            "fails": undone >= TURNS_UNDONE or len(made) == TURNS_MADE and good < TURNS_SHARE_ON * TURNS_MADE}
  need = TURNS_MADE * times
  some = made[-need:]
  good, without = sum(right(e["would"]) for e in some), sum(right(e["sig"]) for e in some)
  return {"good": good, "bad": len(some) - good, "undone": 0, "enough": len(made) >= need, "need": need,
          "works": len(made) >= need and good >= TURNS_SHARE * need and good - without >= TURNS_BETTER}


def count_cameras(events, on, times=1):
  seen = [e for e in events if e["event"] == "camera" and e["mode"] == (ON if on else LOG)]
  need = CAMERAS_SEEN * times
  some = seen[-(CAMERAS_SEEN if on else need):]
  good = sum(e["phone"] == e["limit"] for e in some)
  wrong = sum(e["phone"] != e["limit"] and (e["phone"] is not None or bool(e["passed"])) for e in some)
  c = {"good": good, "bad": len(some) - good, "undone": len(some) - good, "acted": len(some)}
  if on:
    return {**c, "fails": wrong >= CAMERAS_WRONG_ON or len(some) == CAMERAS_SEEN and good < CAMERAS_SHARE_ON * CAMERAS_SEEN}
  enough = len(seen) >= need
  return {**c, "undone": 0, "enough": enough, "need": need, "works": enough and good >= CAMERAS_SHARE * need and wrong <= CAMERAS_WRONG * times}


COUNT = {"places": count_places, "turns": count_turns, "cameras": count_cameras}


# *** the decision ***

def fresh(setting=None):
  """gen 0 is no line's: a line without this file being there does not count."""
  return {"gen": 1, "on": setting == ON, "setting": setting, "ended": 0, "tell": None, "count": None}


KINDS = {"gen": int, "on": bool, "setting": int, "ended": int, "tell": str}


def clean(was):
  """Only what a state can hold: a damaged file must not turn anything on."""
  return {k: was[k] for k, kind in KINDS.items() if isinstance(was, dict) and type(was.get(k)) is kind}


def decide(feature, setting, was, read, usable=True):
  """The feature's new state. was: the one before. read(gen): its log lines since the last change. usable: On would do something now."""
  s = {**fresh(), **clean(was)}
  if setting != s["setting"]:
    # Auto goes on from what the driver had: from On it stays On and is watched
    if setting != AUTO:
      s.update(on=setting == ON, gen=s["gen"] + 1)
    s.update(setting=setting, ended=0, tell=None)
  if setting == OFF:
    s["count"] = None
    return s
  times = AGAIN if s["ended"] else 1
  s["count"] = c = COUNT[feature](read(s["gen"]), s["on"], times)
  if setting != AUTO:
    return s
  if s["on"] and c["fails"]:
    s.update(on=False, gen=s["gen"] + 1, ended=s["ended"] + 1, tell="off")
  elif not s["on"] and c["works"] and usable and s["ended"] < ENDED_MAX:
    s.update(on=True, gen=s["gen"] + 1, tell="on")
  return s


def text(feature, s, usable=True):
  """(what the screens say, off / log / on / ended)"""
  c, setting = s["count"], s["setting"]
  if setting == OFF or c is None:
    return "끔", "off"
  counted = f"맞음 {c['good']}, 헛동작 {c['bad']}"
  undone = f"{'헛동작' if feature == 'cameras' else '되돌림'} {c.get('undone', 0)}/{c.get('acted', 0)}"
  if setting != AUTO:
    return ("직접 켬", "on") if s["on"] else (f"기록만 ({counted})", "log")
  # The count is that of before a change made just now
  if s["on"]:
    return f"자동으로 켬 ({counted if 'works' in c else undone})", "on"
  if "fails" in c:
    return f"자동으로 끔 ({undone})", "ended"
  if s["ended"] >= ENDED_MAX:
    return "맞지 않아 기록만", "ended"
  if not usable:
    return f"기록만, {'카메라 감속' if feature == 'cameras' else '엔진브레이크'} 꺼짐 ({counted})", "log"
  if c["enough"]:
    return f"효과 부족, 더 기록 ({counted})", "log"
  return f"기록 중 {c['good'] + c['bad']}/{c['need']} ({counted})", "log"


# *** the file ***

def load(folder=None):
  try:
    with open(os.path.join(folder or LOG_DIR, STATE), encoding="utf8") as f:
      state = json.load(f)
    return state if isinstance(state, dict) else {}
  except (OSError, ValueError):
    return {}


def _of(feature, folder):
  return clean(load(folder).get(feature))


def effective(feature, setting, folder=None):
  """Off, Log Only or On: what the setting comes to."""
  if setting != AUTO:
    return setting
  return ON if _of(feature, folder).get("on") else LOG


def generation(feature, folder=None):
  return _of(feature, folder).get("gen", 0)


# what to_tell returns, one bit each
TELL = {("places", "on"): 1, ("places", "off"): 2, ("turns", "on"): 4, ("turns", "off"): 8, ("cameras", "on"): 16, ("cameras", "off"): 32}
TELL_PLACES = TELL["places", "on"] | TELL["places", "off"]      # selfdrived tells these two


def to_tell(folder=None):
  return sum(bit for (feature, what), bit in TELL.items() if _of(feature, folder).get("tell") == what)


# What the car does from now on, and where or why: the owner did not understand "감속하는 곳 기억을 켰습니다" (2026-12-30)
NOTICES = {
  1: ("이제 미리 속도를 줄입니다", "자주 브레이크 밟으신 곳에서"),
  2: ("미리 줄이기를 그만합니다", "가스를 자주 밟으셔서 껐습니다"),
  4: ("이제 회전을 제때 시작합니다", "자주 도신 모퉁이에서"),
  8: ("회전 시작을 원래대로 합니다", "기억한 위치가 잘 맞지 않아 껐습니다"),
  16: ("내비가 멈춰도 카메라에서 줄입니다", "전에 지나간 카메라에서만"),
  32: ("기억한 카메라는 쓰지 않습니다", "내비와 잘 맞지 않아 껐습니다"),
}


def notice(bits):
  """The alert's two lines. Two memories changed at once: the first line of each (of the first two, should all have changed)."""
  said = [lines for bit, lines in NOTICES.items() if bits & bit]
  if len(said) > 1:
    return said[0][0], said[1][0]
  return said[0] if said else ("", "")


class Switch:
  def __init__(self, folder=None):
    self.folder = folder or LOG_DIR
    self.path = os.path.join(self.folder, STATE)

  def _read(self, feature):
    path, lines = os.path.join(self.folder, LOGS[feature]), []
    for name in (path + ".1", path):
      if os.path.exists(name):
        with open(name, encoding="utf8", errors="replace") as f:
          lines += f.read().splitlines()
    return lines

  def look(self, settings, usable):
    """settings: {feature: setting}, usable: {feature: bool}. With the ignition off only."""
    before = load(self.folder)
    state = {"lines": [], **{f: before[f] for f in FEATURES if f in before and f not in settings}}
    for feature in settings:
      was = before.get(feature)
      s = decide(feature, settings[feature], was if isinstance(was, dict) else fresh(settings[feature]),
                 lambda gen, feature=feature: parse(self._read(feature), gen), usable[feature])
      state[feature] = s
      if settings[feature] != OFF:
        state["lines"].append([NAMES[feature], *text(feature, s, usable[feature])])
    self._write(state, before)
    return state

  def told(self):
    before = load(self.folder)
    self._write({k: {**v, "tell": None} if k in FEATURES and isinstance(v, dict) else v for k, v in before.items()}, before)

  def _write(self, state, before):
    if state == before:
      return
    os.makedirs(self.folder, exist_ok=True)
    with open(self.path + ".tmp", "w", encoding="utf8") as f:
      json.dump(state, f, ensure_ascii=False)
      f.flush()
      os.fsync(f.fileno())
    os.replace(self.path + ".tmp", self.path)


# *** in the car ***

class Watch:
  """update() about once a second."""

  def __init__(self, switch):
    self.switch = switch
    self.settings = None        # as they were last looked at; None: look again
    self.off_since = None
    self.told = False

  def update(self, now, started_at, settings, usable):
    """now, started_at: time.monotonic(), started_at None with the ignition off."""
    if started_at is not None:
      self.settings = self.off_since = None
      if not self.told and now - started_at >= TOLD_S:
        self.switch.told()
        self.told = True
      return
    self.told = False
    self.off_since = now if self.off_since is None else self.off_since
    if now - self.off_since >= SETTLE_S and (settings, usable) != self.settings:
      self.switch.look(settings, usable)
      self.settings = settings, usable


def setting_of(params, feature):
  try:
    v = int(params.get(PARAMS[feature], return_default=True))
    return v if v in (OFF, LOG, ON, AUTO) else LOG
  except Exception:
    return LOG


def run(sm, params, for_this_car):
  """sm: frogpilotd's own, which it keeps up to date. for_this_car(): whether the car has these memories."""
  from openpilot.common.swaglog import cloudlog
  watch = Watch(Switch())
  while True:
    time.sleep(1)
    try:
      state = sm["deviceState"]
      if sm.recv_time["deviceState"] <= 0. or not for_this_car():       # not known yet whether the ignition is on
        continue
      started_at = (state.startedMonoTime * 1e-9 or time.monotonic()) if state.started else None
      watch.update(time.monotonic(), started_at, {"places": setting_of(params, "places")},
                   {"places": int(params.get("EquinoxEngineBrakeLevel") or 0) > 0})
    except Exception:
      cloudlog.exception("equinox_auto_switch")
      time.sleep(30)
