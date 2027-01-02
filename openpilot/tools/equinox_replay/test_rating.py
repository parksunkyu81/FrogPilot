"""python test_rating.py: the comparison of a rated drive with others, and what the AI is told (rating.py). No logs needed."""
import rating


def drive(stars=0, km=20., speed=30., **counts):
  return {"km": km, "speed": speed, "stars": stars, "counts": dict.fromkeys(rating.INDICATORS, 4) | counts}


def more(c):
  return [r["id"] for r in c["rows"] if r["more"]]


def test_against_the_well_rated_drives_when_there_are_enough():
  others = [drive(5), drive(4), drive(4), *(drive(0, brake=40) for _ in range(9))]
  c = rating.compare(drive(1, brake=20), others)
  assert (c["basis"], c["n"], more(c)) == ("good", 3, ["brake"])


def test_not_rated_drives_are_usual_not_bad():
  c = rating.compare(drive(1, brake=20), [drive(5), drive(5), drive(0), drive(0)])
  assert (c["basis"], c["n"], more(c)) == ("usual", 4, ["brake"])


def test_only_like_traffic():
  assert rating.compare(drive(1), [drive(5, speed=90.) for _ in range(9)]) is None
  assert rating.compare(drive(1), [drive(5, km=1.) for _ in range(9)]) is None
  assert rating.compare(drive(1, km=1.), [drive(5) for _ in range(9)]) is None


def test_one_event_more_is_nothing():
  assert more(rating.compare(drive(1, danger=1), [drive(5, danger=0) for _ in range(3)])) == []
  assert more(rating.compare(drive(1, danger=2), [drive(5, danger=0) for _ in range(3)])) == ["danger"]


def test_turns_that_were_not_judged_are_left_out():
  assert "atc" not in [r["id"] for r in rating.compare(drive(1, atc=None), [drive(5) for _ in range(3)])["rows"]]


def test_the_ai_hears_only_of_rated_drives():
  s = {"stars": 2, "time": None, "km": 9., "part": False, "compare": None}
  assert rating.brief(["b"], {"a": s}) == []
  text = "\n".join(rating.brief(["a", "b"], {"a": s}))
  assert "별 2개" in text and "평가하지 않은 주행: b" in text and "평가만으로 값을 바꾸지 않는다" in text


if __name__ == "__main__":
  tests = [f for name, f in list(globals().items()) if name.startswith("test_")]
  for f in tests:
    f()
  print(f"{len(tests)} passed")
