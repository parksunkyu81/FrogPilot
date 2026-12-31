#pragma once

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <string>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

// Equinox custom: how satisfied the driver was with a drive on openpilot, 1 to 5 stars, given in the trip summary in P
// (equinox_trip_summary.cc). One line per tap in /data/log/equinox/ratings.jsonl, the last line of a route counts:
//
//   {"route": "0000004c--f6b74c3d9a", "stars": 4, "time": 1798700000, "km": 12.3}
//
// stars 0: taken back. km: how far the drive had come. time: the comma 3's clock, which can be wrong (equinox_trip_history.py): the route is
// what matches a rating to its drive. Read by frogpilot/controls/lib/equinox_drive_rating.py. Only the standard library: the test builds it alone.
namespace equinox_drive_rating {

inline std::string folder() {
  const char *dir = std::getenv("EQUINOX_LOG_DIR");
  return dir != nullptr ? dir : "/data/log/equinox";
}

inline std::string path() { return folder() + "/ratings.jsonl"; }

// 0: not rated
inline int read(const std::string &route) {
  int stars = 0;
  if (route.empty()) return stars;
  const std::string ours = "{\"route\": \"" + route + "\", \"stars\": ";
  std::ifstream file(path());
  for (std::string line; std::getline(file, line);) {
    // Without its end it was cut off by a loss of power
    if (line.rfind(ours, 0) != 0 || line.back() != '}') continue;
    const char c = line[ours.size()];
    if (c >= '0' && c <= '5') stars = c - '0';
  }
  return stars;
}

// false: not on the disk
inline bool save(const std::string &route, int stars, float km) {
  if (route.empty() || route.find_first_of("\"\\\n") != std::string::npos || stars < 0 || stars > 5) return false;
  char rest[96];
  std::snprintf(rest, sizeof(rest), "\", \"stars\": %d, \"time\": %lld, \"km\": %.1f}\n", stars, static_cast<long long>(std::time(nullptr)), km);
  // In front of the line, too: the one before may have been cut off
  const std::string line = "\n{\"route\": \"" + route + rest;

  mkdir(folder().c_str(), 0775);
  const int fd = open(path().c_str(), O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0664);
  if (fd < 0) return false;
  const bool written = write(fd, line.data(), line.size()) == static_cast<ssize_t>(line.size()) && fsync(fd) == 0;
  return close(fd) == 0 && written;
}

}  // namespace equinox_drive_rating
