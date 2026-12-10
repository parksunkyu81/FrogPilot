#pragma once

#include <QJsonObject>

#include "selfdrive/ui/ui.h"
#include "frogpilot/ui/frogpilot_ui.h"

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
  bool engaged = false;
  bool launch_active = false; // frogpilotPlan.equinoxLaunchActive
  bool long_active = false;   // ACC tile
  bool lat_active = false;    // LKAS tile
  float t_follow = 0.0f;
  int personality = 1;        // 0 SHT, 1 MID, 2 LONG
  int pedal_level_setting = 1;  // EquinoxPedalLevel: 0 LOW, 1 MID, 2 HIGH, 3 AUTO
  int pedal_level_live = 1;     // frogpilotPlan.equinoxPedalLevel (AUTO's current pick)
  bool launch_boost = false;    // EquinoxLaunchBoost (자동 출발 tile)

  // Wheel
  float steering_angle = 0.0f;
  bool steering_pressed = false;

  // TmapNDA (equinoxNavi); everything below is zero unless nda_fresh
  bool nda_fresh = false;
  int nda_active = 0;
  bool is_highway = false;
  int road_limit = 0;
  int cam_type = 0;
  int cam_limit = 0;
  int cam_dist = 0;
  int sec_limit = 0;
  int sec_dist = 0;
  int bump_dist = 0;

  // FrogPilot's speed limit, shown on the board when TmapNDA has none (km/h)
  int slc_limit_kph = 0;

  // Lead
  bool lead_status = false;
  float lead_d = 0.0f;
  float lead_v = 0.0f;
  bool model_lead = false;
  float model_lead_d = 0.0f;
  float model_lead_v = 0.0f;
};

void fillEquinoxHudData(EquinoxHudData &d, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles);
