#pragma once

#include <QColor>
#include <QJsonObject>
#include <QString>

#include "selfdrive/ui/ui.h"
#include "frogpilot/ui/frogpilot_ui.h"
#include "frogpilot/ui/qt/onroad/equinox_turn_memory_pin.h"

// Equinox custom: every value the 0.8.14 HUD reads, filled once per frame from
// FrogPilot's messages (docs/equinox/hud_port_design.md §3). The drawing code
// in equinox_hud.cc reads only this, so a renamed FrogPilot field breaks here
// and nowhere else.
struct EquinoxHudData {
  bool started = false;
  bool is_metric = true;

  // Info line beside the clock
  float lat_accel_factor = 0.0f;
  float friction = 0.0f;
  float steer_ratio = 0.0f;

  // Speed panel (km/h)
  float v_ego = 0.0f;         // m/s, for the lead gap
  float v_ego_kph = 0.0f;
  float a_ego = 0.0f;
  bool cruise_set = false;
  float cruise_kph = 0.0f;    // carState.vCruiseCluster
  float apply_kph = 0.0f;     // frogpilotPlan.vCruise: the target after SLC / CSC

  // Status tiles
  float pedal_out = 0.0f;     // comma pedal command, carOutput.actuatorsOutput.gas (0..0.85)
  float steer_out = 0.0f;     // |carOutput.actuatorsOutput.torque|, 0..1 of STEER_MAX
  bool gas_pressed = false;
  bool brake_pressed = false;
  bool park_brake = false;      // the car holds itself: Auto Hold, or the park brake in P
  bool engaged = false;
  bool launch_active = false; // frogpilotPlan.equinoxLaunchActive
  bool engine_brake = false;  // frogpilotCarState.equinoxEbHolding: only while it holds the pedal down
  int brake_place = 0;        // frogpilotPlan.equinoxBrakePlace: 0 none, 1 this brake was saved, 2 a remembered place ahead, 3 it eases the pedal
  bool long_active = false;   // ACC tile: engaged and not paused by MAIN (brake does not count)
  bool lat_active = false;    // LKAS tile
  float t_follow = 0.0f;
  int personality = 1;        // 1 Standard, 2 Relaxed (never 0 Aggressive on this car)
  bool traffic_mode = false;  // Traffic, on top of the personality
  int pedal_level_setting = 1;  // EquinoxPedalLevel: 0 LOW, 1 MID, 2 HIGH, 3 AUTO
  int pedal_level_live = 1;     // frogpilotPlan.equinoxPedalLevel (AUTO's current pick)
  bool launch_boost = false;    // EquinoxLaunchBoost (자동 출발 tile)

  // Device column right of the tiles (deviceState, the sidebar's TEMP / CPU /
  // MEMORY). Levels: 0 normal, 1 warning, 2 danger, as the sidebar colours them.
  bool device_seen = false;
  int temp_c = 0;
  int cpu_pct = 0;
  int memory_pct = 0;
  int temp_level = 0;
  int cpu_level = 0;
  int memory_level = 0;

  float fuel_level_pct = 0.0f;  // the tank, 0 unknown (연료 잔량, the 페달 상태 tile in P and the drive info)
  float trip_fuel_l = 0.0f;     // this drive, 0 unknown
  float trip_km_per_l = 0.0f;   // this drive's average, 0 unknown or too early to tell

  // No fuel goes into the engine (coasting), and the share of this drive's moving time that was so, %
  bool fuel_cut = false;
  int fuel_cut_pct = 0;

  // Gear / RPM tile column after 페달 상태 / 페달 강도 (TASK-250, TASK-275): frogpilotCarState's
  // Equinox gear (0 unknown), the gear being shifted to, and the engine speed
  bool gear_seen = false;
  int gear_shifter = 0;       // carState.gearShifter
  int gear = 0;
  int gear_target = 0;
  int engine_rpm = 0;

  // Tire pressures, whole psi, left front / right front / left rear / right rear; 0 unknown
  int tire_psi[4] = {0, 0, 0, 0};

  // Particulate filter: regenerating and about how many more minutes (0 any moment now, below that unknown), else how full in % (0 unknown)
  bool dpf_regen = false;
  int dpf_minutes_left = -1;
  int dpf_soot = 0;

  // Wheel
  float steering_angle = 0.0f;
  bool steering_pressed = false;

  // TmapNDA (equinoxNavi); everything below is zero unless nda_fresh
  bool nda_fresh = false;
  int nda_active = 0;
  int road_limit = 0;
  int cam_type = 0;
  int cam_limit = 0;
  int cam_dist = 0;
  int sec_limit = 0;
  int sec_dist = 0;
  int bump_dist = 0;

  // Turn-info box and route map (U3), from equinoxNavi while nda_fresh
  int turn_info = 0;          // xTurnInfo: 1 left, 2 right, 3/4 fork, 5 rotary, 6 toll, 7 U-turn, 8 destination
  float dist_to_turn = 0.0f;  // xDistToTurn [m]
  int go_pos_dist = 0;        // metres to the destination, 0 without a route
  int go_pos_time = 0;        // seconds to the destination
  QString tbt_text;
  QString sdi_descr;
  QString road_name;
  QString atc_type;           // "none" until ATC (P2)

  // Lane change state / direction (modelV2.meta), for the route map's zoomed view
  int lc_state = 0;
  int lc_dir = 0;

  // Blind Zone Alert (carState)
  bool blindspot_left = false;
  bool blindspot_right = false;

  // FrogPilot's speed limit, shown on the board when TmapNDA has none (km/h)
  int slc_limit_kph = 0;

  // Lead
  bool lead_status = false;
  float lead_d = 0.0f;
  float lead_v = 0.0f;
  int lead_target_d = 0;   // the planner's following distance, m; 0 without one
};

void fillEquinoxHudData(EquinoxHudData &d, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles);

// Equinox custom: the corner ahead the turn memory knows (equinoxNavi.turnMemoryDist)
void updateEquinoxTurnPin(EquinoxTurnPinHold &pin, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles);

// Equinox custom: the blinker on the screen border and its lane-change label
// (0.8.14 OnroadWindow::updateState, drawTurnSignals, laneChangeStage). One
// stage per frame, worked out by FrogPilotAnnotatedCameraWidget::updateState:
// FrogPilotOnroadWindow paints the border strip, EquinoxHud the label.
struct EquinoxBlink {
  int side = 0;       // 0 off, 1 left, 2 right, 3 hazards (both)
  bool lit = false;   // in the lit part of the blink period
  int stage = 0;      // equinoxLaneStageColor
  QString label;      // 차선변경 중, 자동 대기, ...; empty with hazards or nothing to say
};

// 0 sky blue (the driver moves over), 1 / 2 orange (2 blinks faster), 3 red
// (blocked), 4 green (the car will move over by itself)
QColor equinoxLaneStageColor(int stage);

class EquinoxLaneStage {
public:
  void update(EquinoxBlink &b, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles);

private:
  int stage(const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles, QString *label);

  double turn_desire_t_ = -1e9;
  bool turn_slow_ = false;
};
