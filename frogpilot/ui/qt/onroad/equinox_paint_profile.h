#pragma once

// Equinox custom: where the onroad UI's CPU goes while the 0.8.14 HUD is on
// (0.8.14 selfdrive/ui/qt/paint_profile.h, on FrogPilot's paint steps).
//
// Each step of AnnotatedCameraWidget::paintGL, and each part of
// EquinoxHud::draw, is timed on the GUI thread's own CPU clock. Every 10 s one
// JSON line goes to /data/log/equinox/ui_paint.jsonl: paints per second, mean
// and max CPU ms per paint for each step, and the GUI thread's and the whole
// process's share of a core. Rotated past 2 MB (one .1 kept).
//
// Cost: two clock_gettime calls per step, ~15 per paint, at 20 paints a
// second -- a few microseconds a paint. Only while the HUD is on.

#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>

namespace equinox_paint_profile {

enum Section {
  CAMERA, HUD_STATE, MODEL, DMON, HUD, FROGPILOT_WIDGETS,
  // Split of hud, which stays the total
  H_HEADER, H_SPEED, H_SPEED_LIMIT, H_TURN_LABEL, H_TURN_INFO, H_BOTTOM_ICONS, H_ROUTE_MAP, H_BLIND_SPOT, H_STEER_GAUGES,
  COUNT
};
inline const char *const NAMES[COUNT] = {
  "camera", "hud_state", "model", "dmon", "hud", "frogpilot_widgets",
  "h_header", "h_speed", "h_speed_limit", "h_turn_label", "h_turn_info", "h_bottom_icons", "h_route_map", "h_blind_spot", "h_steer_gauges",
};

inline const char *LOG_DIR = "/data/log/equinox";
inline const char *LOG_PATH = "/data/log/equinox/ui_paint.jsonl";
constexpr long LOG_MAX_BYTES = 2 * 1024 * 1024;
constexpr double WINDOW_MS = 10000.0;

inline double acc[COUNT] = {};
inline double mx[COUNT] = {};
inline double mark_t = 0.0;
inline double sub_t = 0.0;
inline int paints = 0;
inline double window_wall0 = 0.0;
inline double window_thread0 = 0.0;
inline long window_ticks0 = -1;

inline double thread_cpu_ms() {
  timespec ts;
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
}

inline double wall_ms() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
}

inline void add(Section s, double d) {
  acc[s] += d;
  if (d > mx[s]) mx[s] = d;
}

inline void begin() { mark_t = thread_cpu_ms(); }

inline void mark(Section s) {
  const double now = thread_cpu_ms();
  add(s, now - mark_t);
  mark_t = now;
}

// Parts inside one mark() step, on their own clock
inline void sub_begin() { sub_t = thread_cpu_ms(); }
inline void sub_mark(Section s) {
  const double now = thread_cpu_ms();
  add(s, now - sub_t);
  sub_t = now;
}

inline long process_ticks() {
  FILE *f = fopen("/proc/self/stat", "r");
  if (!f) return -1;
  char buf[1024];
  const size_t n = fread(buf, 1, sizeof(buf) - 1, f);
  fclose(f);
  buf[n] = 0;
  const char *p = strrchr(buf, ')');
  if (!p) return -1;
  long utime = 0, stime = 0;
  // fields after ')': state(3) ... utime(14) stime(15)
  int field = 2;
  for (const char *c = p + 1; *c && field < 15; c++) {
    if (*c == ' ') {
      field++;
      if (field == 14) utime = strtol(c + 1, nullptr, 10);
      if (field == 15) stime = strtol(c + 1, nullptr, 10);
    }
  }
  return utime + stime;
}

inline void reset_window(double now_wall) {
  for (int i = 0; i < COUNT; i++) acc[i] = mx[i] = 0.0;
  paints = 0;
  window_wall0 = now_wall;
  window_thread0 = thread_cpu_ms();
  window_ticks0 = process_ticks();
}

// At the end of every paint with the HUD on. A gap (the HUD was off, or the
// car offroad) starts a new window rather than averaging over it.
inline void paint_done() {
  const double now = wall_ms();
  if (window_wall0 == 0.0 || now - window_wall0 > 3 * WINDOW_MS) {
    reset_window(now);
    return;
  }
  paints++;
  const double dt = now - window_wall0;
  if (dt < WINDOW_MS) return;

  const double gui_pct = 100.0 * (thread_cpu_ms() - window_thread0) / dt;
  const long ticks = process_ticks();
  const double proc_pct = (ticks >= 0 && window_ticks0 >= 0)
                            ? 100.0 * (ticks - window_ticks0) * (1000.0 / sysconf(_SC_CLK_TCK)) / dt
                            : -1.0;
  std::string line = "{\"unix_s\":" + std::to_string((long)time(nullptr)) +
                     ",\"window_s\":" + std::to_string(dt / 1000.0) +
                     ",\"paints_per_s\":" + std::to_string(paints * 1000.0 / dt) +
                     ",\"gui_thread_pct\":" + std::to_string(gui_pct) +
                     ",\"process_pct\":" + std::to_string(proc_pct);
  for (int pass = 0; pass < 2; pass++) {
    line += pass == 0 ? ",\"mean_ms\":{" : "},\"max_ms\":{";
    for (int i = 0; i < COUNT; i++) {
      const double v = pass == 0 ? (paints > 0 ? acc[i] / paints : 0.0) : mx[i];
      char item[64];
      snprintf(item, sizeof(item), "%s\"%s\":%.3f", i ? "," : "", NAMES[i], v);
      line += item;
    }
  }
  line += "}}\n";

  mkdir(LOG_DIR, 0775);
  FILE *probe = fopen(LOG_PATH, "r");
  if (probe) {
    fseek(probe, 0, SEEK_END);
    const long size = ftell(probe);
    fclose(probe);
    if (size > LOG_MAX_BYTES) rename(LOG_PATH, (std::string(LOG_PATH) + ".1").c_str());
  }
  if (FILE *f = fopen(LOG_PATH, "a")) {
    fwrite(line.data(), 1, line.size(), f);
    fclose(f);
  }
  reset_window(now);
}

}  // namespace equinox_paint_profile
