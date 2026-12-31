import json
import os
import shutil
import subprocess

from openpilot.frogpilot.controls.lib.equinox_drive_rating import dump, merge, of_drive, parse

HEADER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../ui/equinox_drive_rating.h")
COMPILER = next((c for c in ("clang++", "g++") if shutil.which(c)), None) if os.name == "posix" else None

A, B = "0000004c--f6b74c3d9a", "0000004d--0123456789"

# <route> <stars> <km> saves, <route> alone reads
PROGRAM = """
#include "%s"
int main(int argc, char **argv) {
  if (argc == 2) return equinox_drive_rating::read(argv[1]);
  return equinox_drive_rating::save(argv[1], atoi(argv[2]), atof(argv[3])) ? 0 : 1;
}
"""


def line(route, stars, time=1798700000, km=5.0):
  return json.dumps({"route": route, "stars": stars, "time": time, "km": km})


def test_the_last_tap_counts():
  found = parse([line(A, 2), line(B, 5), line(A, 4)])
  assert (found[A]["stars"], found[B]["stars"]) == (4, 5)


def test_not_rated_is_no_low_score():
  found = parse([line(A, 1), line(A, 0)])
  assert of_drive(found, A) is None                  # taken back
  assert of_drive(found, B) is None                  # never given


def test_broken_lines_are_left_out():
  found = parse(["", "\n", line(A, 3), '{"route": "' + A + '", "sta', line(A, 6), line(A, True), "[]", "7", '{"route": "x", "stars": 3}'])
  assert [(r, d["stars"]) for r, d in found.items()] == [(A, 3)]


def test_a_rating_given_on_the_way():
  found = parse([line(A, 4, km=3.2)])
  assert of_drive(found, A, km=10.0)["part"]
  assert not of_drive(found, A, km=3.4)["part"]      # the log ends a little later than the tap
  assert not of_drive(found, A)["part"]


def test_the_comma_3_changes_a_rating_and_loses_its_file():
  here = parse([line(A, 2), line(B, 5)])
  assert merge(here, parse([line(A, 4)]))[A]["stars"] == 4
  assert merge(here, parse([line(A, 0)]))[A]["stars"] == 0
  assert merge(here, {}) == here
  assert parse(dump(here).splitlines()) == here


def test_what_the_screen_writes(tmp_path):
  """The screen's own code, built alone. Only where there is a compiler: on the comma 3."""
  if COMPILER is None:
    return
  (tmp_path / "main.cc").write_text(PROGRAM % os.path.abspath(HEADER))
  program, folder = str(tmp_path / "rating"), tmp_path / "equinox"
  subprocess.run([COMPILER, "-std=c++17", "-Wall", "-Werror", "-o", program, str(tmp_path / "main.cc")], check=True)

  def run(*args):
    return subprocess.run([program, *args], env={**os.environ, "EQUINOX_LOG_DIR": str(folder)}, check=False).returncode

  def found():
    return parse((folder / "ratings.jsonl").read_text().splitlines())

  assert run(A) == 0                                 # no file yet
  assert run(A, "4", "12.34") == 0
  assert (run(A), run(B)) == (4, 0)
  assert (found()[A]["stars"], found()[A]["km"]) == (4, 12.3)
  assert run(A, "2", "15") == 0 and run(B, "5", "3") == 0
  assert (run(A), run(B), found()[A]["stars"]) == (2, 5, 2)

  with open(folder / "ratings.jsonl", "a") as f:     # a loss of power
    f.write('{"route": "' + A + '", "stars": 1, "ti')
  assert (run(A), found()[A]["stars"]) == (2, 2)
  assert run(A, "3", "16") == 0
  assert (run(A), found()[A]["stars"]) == (3, 3)
  assert run(A, "0", "16") == 0
  assert run(A) == 0 and of_drive(found(), A) is None

  assert run("", "3", "1") == 1 and run(A, "6", "1") == 1
  assert found()[A]["stars"] == 0
