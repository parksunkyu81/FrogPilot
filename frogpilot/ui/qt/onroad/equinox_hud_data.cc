#include "frogpilot/ui/qt/onroad/equinox_hud_data.h"

#include <algorithm>
#include <cmath>

#include "common/timing.h"

// equinoxNavi comes at 10 Hz whether or not the phone is linked. A message
// older than 2 s means equinox_nda itself has stopped; no packet from the
// phone for 6 s (equinox_nda LINK_TIMEOUT_S) means the link is gone. Either
// way nothing from TmapNDA stays on screen (design §5-3).
static constexpr uint64_t NDA_MSG_TIMEOUT_NS = 2000000000ULL;
static constexpr float NDA_LINK_TIMEOUT_S = 6.0f;

static bool ndaAlive(const SubMaster &fpsm) {
  return fpsm.rcv_frame("equinoxNavi") > 0 && nanos_since_boot() - fpsm.rcv_time("equinoxNavi") <= NDA_MSG_TIMEOUT_NS;
}

static bool ndaFresh(const SubMaster &fpsm) {
  const float packet_age = fpsm["equinoxNavi"].getEquinoxNavi().getLastPacketAgeS();
  return ndaAlive(fpsm) && packet_age >= 0.0f && packet_age < NDA_LINK_TIMEOUT_S;
}

// TmapNDA sends a fixed 150 m once a bump's distance reaches 0 (just passed):
// not a real bump (0.8.14 BUMP_PLACEHOLDER_DIST).
static constexpr int SPEED_BUMP_CAM_TYPE = 22;
static constexpr int BUMP_PLACEHOLDER_DIST = 150;

void fillEquinoxHudData(EquinoxHudData &d, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles) {
  const SubMaster &sm = *(s.sm);
  const SubMaster &fpsm = *(fs.sm);

  d.is_metric = s.scene.is_metric;
  d.started = s.scene.started && sm.rcv_frame("carState") >= s.scene.started_frame;

  const auto &car_state = sm["carState"].getCarState();
  const auto &car_control = fpsm["carControl"].getCarControl();
  const auto &actuators_output = fpsm["carOutput"].getCarOutput().getActuatorsOutput();
  const auto &frogpilot_plan = fpsm["frogpilotPlan"].getFrogpilotPlan();
  const auto &selfdrive_state = sm["selfdriveState"].getSelfdriveState();

  // Info line
  const auto &torque_params = fpsm["liveTorqueParameters"].getLiveTorqueParameters();
  d.lat_accel_factor = torque_params.getLatAccelFactorFiltered();
  d.friction = torque_params.getFrictionCoefficientFiltered();
  d.steer_ratio = fpsm["liveParameters"].getLiveParameters().getSteerRatio();

  // Speed panel: the cluster speed, as FrogPilot's own speed readout shows it
  const float v_cluster = car_state.getVEgoCluster();
  d.v_ego = std::max(0.0f, car_state.getVEgo());
  d.v_ego_kph = std::max(0.0f, (v_cluster != 0.0f ? v_cluster : car_state.getVEgo()) * (float)MS_TO_KPH);
  d.a_ego = car_state.getAEgo();
  d.cruise_kph = car_state.getVCruiseCluster();
  d.cruise_set = d.cruise_kph > 0.0f && d.cruise_kph < 255.0f;
  // in a curve the planner may see more than the curve speed (equinox_corner.py EquinoxCurveExit): show the curve speed
  d.apply_kph = (frogpilot_plan.getCscControllingSpeed() ? frogpilot_plan.getCscSpeed() : frogpilot_plan.getVCruise()) * (float)MS_TO_KPH;

  // Tiles
  d.pedal_out = actuators_output.getGas();
  d.steer_out = std::min(1.0f, std::abs(actuators_output.getTorque()));
  d.gas_pressed = car_state.getGasPressed();
  d.brake_pressed = car_state.getBrakePressed();
  d.engaged = selfdrive_state.getEnabled();
  d.launch_active = frogpilot_plan.getEquinoxLaunchActive();
  d.engine_brake = fpsm["frogpilotCarState"].getFrogpilotCarState().getEquinoxEbHolding();
  const bool plan_fresh = fpsm.rcv_frame("frogpilotPlan") > 0 && nanos_since_boot() - fpsm.rcv_time("frogpilotPlan") <= 1000000000ULL;
  d.brake_place = plan_fresh ? frogpilot_plan.getEquinoxBrakePlace() : 0;
  d.lat_active = car_control.getLatActive();
  d.t_follow = frogpilot_plan.getTFollow();
  d.personality = std::clamp(static_cast<int>(selfdrive_state.getPersonality()), 0, 2);
  d.traffic_mode = fpsm["frogpilotCarState"].getFrogpilotCarState().getTrafficModeEnabled();
  d.pedal_level_setting = toggles.value(QLatin1String("equinox_pedal_level")).toInt(1);
  d.pedal_level_live = frogpilot_plan.getEquinoxPedalLevel();
  d.launch_boost = toggles.value(QLatin1String("equinox_launch_boost")).toBool();

  // Device column: the sidebar's values and limits (Sidebar::updateState)
  const auto &device_state = sm["deviceState"].getDeviceState();
  d.device_seen = sm.rcv_frame("deviceState") > 0;
  d.temp_c = static_cast<int>(std::lround(device_state.getMaxTempC()));
  const auto cpu_loads = device_state.getCpuUsagePercent();
  int cpu_sum = 0;
  for (const int load : cpu_loads) cpu_sum += load;
  d.cpu_pct = cpu_loads.size() > 0 ? cpu_sum / static_cast<int>(cpu_loads.size()) : 0;
  d.memory_pct = device_state.getMemoryUsagePercent();
  auto usage_level = [](int pct) { return pct >= 85 ? 2 : pct >= 70 ? 1 : 0; };
  d.cpu_level = usage_level(d.cpu_pct);
  d.memory_level = usage_level(d.memory_pct);
  const auto thermal = device_state.getThermalStatus();
  d.temp_level = thermal == cereal::DeviceState::ThermalStatus::GREEN ? 0
                 : thermal == cereal::DeviceState::ThermalStatus::YELLOW ? 1 : 2;

  // Gear / RPM: frogpilotCarState comes with carState at 100 Hz
  const auto &fp_car_state = fpsm["frogpilotCarState"].getFrogpilotCarState();
  d.gear_seen = fpsm.rcv_frame("frogpilotCarState") > 0 &&
                nanos_since_boot() - fpsm.rcv_time("frogpilotCarState") <= 1000000000ULL;
  d.gear_shifter = static_cast<int>(car_state.getGearShifter());
  d.gear = fp_car_state.getEquinoxGear();
  d.gear_target = fp_car_state.getEquinoxGearTarget();
  d.fuel_level_pct = d.gear_seen ? fp_car_state.getEquinoxFuelLevel() : 0.0f;
  d.fuel_cut = d.gear_seen && fp_car_state.getEquinoxFuelCut();
  const float moving_s = fp_car_state.getEquinoxTripMovingTime();
  d.fuel_cut_pct = moving_s > 0.0f
    ? std::clamp(static_cast<int>(std::lround(100.0f * fp_car_state.getEquinoxTripFuelCutTime() / moving_s)), 0, 99) : 0;
  d.park_brake = fp_car_state.getEquinoxParkBrake();
  d.engine_rpm = static_cast<int>(std::lround(fp_car_state.getEquinoxEngineRpm()));

  // Tire box
  constexpr float KPA_PER_PSI = 6.89476f;
  const float tire_kpa[4] = {fp_car_state.getEquinoxTirePressureLF(), fp_car_state.getEquinoxTirePressureRF(),
                             fp_car_state.getEquinoxTirePressureLR(), fp_car_state.getEquinoxTirePressureRR()};
  for (int i = 0; i < 4; i++) {
    d.tire_psi[i] = d.gear_seen ? static_cast<int>(std::lround(tire_kpa[i] / KPA_PER_PSI)) : 0;
  }

  // Particulate filter box
  d.dpf_regen = d.gear_seen && fp_car_state.getEquinoxDpfRegen() == 2;
  d.dpf_minutes_left = fp_car_state.getEquinoxDpfRegenLeft();
  d.dpf_soot = d.gear_seen ? fp_car_state.getEquinoxDpfSoot() : 0;

  // ACC tile: on while openpilot is engaged and MAIN has not paused the pedal, as 0.8.14 showed it.
  // Not carControl.longActive: that drops for every brake press, while openpilot stays engaged (TASK-269).
  d.long_active = d.engaged && !fp_car_state.getPauseLongitudinal();

  // Wheel
  d.steering_angle = car_state.getSteeringAngleDeg();
  d.steering_pressed = car_state.getSteeringPressed();

  // TmapNDA
  const auto &navi = fpsm["equinoxNavi"].getEquinoxNavi();
  d.nda_fresh = ndaFresh(fpsm);
  if (d.nda_fresh) {
    d.nda_active = navi.getActive();
    d.is_highway = navi.getIsHighway();
    d.road_limit = navi.getRoadLimitSpeed();
    d.cam_type = navi.getCamType();
    d.cam_limit = navi.getCamLimitSpeed();
    d.cam_dist = navi.getCamLimitSpeedLeftDist();
    d.sec_limit = navi.getSectionLimitSpeed();
    d.sec_dist = navi.getSectionLeftDist();
    // 0.8.14 showed a bump only while its SpeedBumpPlanner approached one; that
    // planner is P2, so until then TmapNDA's own distance, without the
    // just-passed placeholder.
    int bump = navi.getBumpLeftDist();
    if (bump <= 0 && d.cam_type == SPEED_BUMP_CAM_TYPE) bump = d.cam_dist;
    d.bump_dist = (bump > 0 && bump != BUMP_PLACEHOLDER_DIST) ? bump : 0;
    d.turn_info = navi.getXTurnInfo();
    d.dist_to_turn = navi.getXDistToTurn();
    d.go_pos_dist = navi.getGoPosDist();
    d.go_pos_time = navi.getGoPosTime();
    d.tbt_text = QString::fromUtf8(navi.getTbtMainText().cStr()).trimmed();
    d.sdi_descr = QString::fromUtf8(navi.getSdiDescr().cStr());
    d.road_name = QString::fromUtf8(navi.getPosRoadName().cStr());
    d.atc_type = QString::fromUtf8(navi.getAtcType().cStr());
  } else {
    d.nda_active = 0;
    d.is_highway = false;
    d.road_limit = d.cam_type = d.cam_limit = d.cam_dist = d.sec_limit = d.sec_dist = d.bump_dist = 0;
    d.turn_info = d.go_pos_dist = d.go_pos_time = 0;
    d.dist_to_turn = 0.0f;
    d.tbt_text.clear();
    d.sdi_descr.clear();
    d.road_name.clear();
    d.atc_type.clear();
    // A remembered camera needs no phone (equinox_camera_memory.py): the car slows for it, so its sign shows
    if (ndaAlive(fpsm) && navi.getCamFromMemory()) {
      d.cam_type = navi.getCamType();
      d.cam_limit = navi.getCamLimitSpeed();
      d.cam_dist = navi.getCamLimitSpeedLeftDist();
    }
  }

  const auto &meta = sm["modelV2"].getModelV2().getMeta();
  d.lc_state = static_cast<int>(meta.getLaneChangeState());
  d.lc_dir = static_cast<int>(meta.getLaneChangeDirection());

  d.blindspot_left = car_state.getLeftBlindspot();
  d.blindspot_right = car_state.getRightBlindspot();

  const float slc_limit = frogpilot_plan.getSlcSpeedLimit();
  d.slc_limit_kph = slc_limit > 0.0f ? static_cast<int>(std::lround(slc_limit * MS_TO_KPH)) : 0;

  // Lead
  const auto &lead_one = sm["radarState"].getRadarState().getLeadOne();
  d.lead_status = lead_one.getStatus();
  d.lead_d = lead_one.getDRel();
  d.lead_v = lead_one.getVLead();
  d.lead_target_d = static_cast<int>(frogpilot_plan.getDesiredFollowDistance());
}

void updateEquinoxTurnPin(EquinoxTurnPinHold &pin, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles) {
  const SubMaster &sm = *(s.sm);
  const SubMaster &fpsm = *(fs.sm);

  const auto &car_state = sm["carState"].getCarState();
  const auto &navi = fpsm["equinoxNavi"].getEquinoxNavi();
  const auto &fp_model = fpsm["frogpilotModelV2"].getFrogpilotModelV2();

  // As modeld and equinox_desire.py have it: with any of these off the memory starts no turn
  const bool eq_lc = fp_model.getEquinoxLaneChangeActive() && fpsm.rcv_frame("frogpilotModelV2") > 0 &&
                     nanos_since_boot() - fpsm.rcv_time("frogpilotModelV2") <= 1000000000ULL;
  const int atc = toggles.value(QLatin1String("equinox_atc")).toInt();
  const bool steering = (sm["selfdriveState"].getSelfdriveState().getActive() ||
                         fpsm["frogpilotCarState"].getFrogpilotCarState().getAlwaysOnLateralEnabled()) &&
                        fpsm["frogpilotPlan"].getFrogpilotPlan().getLateralCheck();

  EquinoxTurnPinInput in;
  in.mode = toggles.value(QLatin1String("equinox_turn_memory")).toInt();
  in.can_start = eq_lc && steering && (atc == 1 || atc == 2) && toggles.value(QLatin1String("equinox_turn_desire")).toBool();
  // 5-8: a known corner without a navigation turn, for the driver's blinker (equinox_turn_memory.ALONE, AHEAD): left is odd. It needs no phone.
  const int start = navi.getTurnMemoryStart();
  const bool alone = start >= 5 && start <= 8;
  if (alone ? ndaAlive(fpsm) : ndaFresh(fpsm)) {
    in.side = alone ? (start % 2 == 1 ? 1 : 2) : navi.getXTurnInfo();
    in.dist = navi.getTurnMemoryDist();
  }
  in.blinker_left = car_state.getLeftBlinker();
  in.blinker_right = car_state.getRightBlinker();
  in.latched = eq_lc ? fp_model.getEquinoxTurnLatched() : 0;

  pin.update(in, nanos_since_boot() * 1e-9);
}

QColor equinoxLaneStageColor(int stage) {
  switch (stage) {
    case 1:
    case 2: return QColor(255, 140, 0);   // 2 blinks faster
    case 3: return QColor(255, 40, 40);
    case 4: return QColor(0, 230, 90);
    default: return QColor(0, 180, 255);
  }
}

// 0.8.14 OnroadWindow::updateState: the border's side blinks with the driver's
// blinker, lit 55% of an 800 ms period (460 ms while the car is moving over);
// hazards light both sides, orange.
void EquinoxLaneStage::update(EquinoxBlink &b, const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles) {
  const auto &car_state = (*s.sm)["carState"].getCarState();
  const bool l = car_state.getLeftBlinker(), r = car_state.getRightBlinker();
  b.side = l ? (r ? 3 : 1) : (r ? 2 : 0);
  b.lit = false;
  b.stage = 0;
  b.label.clear();
  if (b.side == 0) return;
  QString label;
  b.stage = b.side == 3 ? 1 : stage(s, fs, toggles, &label);
  // 0.8.14 drawTurnSignals: no label with hazards
  if (b.side != 3) b.label = label;
  const double period = b.stage == 2 ? 460.0 : 800.0;
  b.lit = std::fmod(millis_since_boot(), period) / period < 0.55;
}

// 0.8.14 laneChangeStage on FrogPilot's messages: lateralPlan's lane change
// state is modelV2.meta's (modeld takes it from equinox_desire.py when the
// 0.8.14 lane change runs), the rest frogpilotModelV2.equinox*, the
// LaneChangeLowSpeed and auto lane change settings the toggles that drive
// equinox_desire.py (EquinoxLaneChangeLowSpeed, NudgelessLaneChange).
int EquinoxLaneStage::stage(const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles, QString *label) {
  using LCS = cereal::LaneChangeState;
  using LCD = cereal::LaneChangeDirection;
  const SubMaster &sm = *(s.sm);
  const SubMaster &fpsm = *(fs.sm);
  const auto &car_state = sm["carState"].getCarState();
  const auto &meta = sm["modelV2"].getModelV2().getMeta();
  const auto &fp_model = fpsm["frogpilotModelV2"].getFrogpilotModelV2();
  // Without the 0.8.14 lane change (EquinoxLaneChange off, or it failed and
  // modeld went back to FrogPilot's) its own fields are stale: read none.
  const bool eq_lc = fp_model.getEquinoxLaneChangeActive() &&
                     fpsm.rcv_frame("frogpilotModelV2") > 0 &&
                     nanos_since_boot() - fpsm.rcv_time("frogpilotModelV2") <= 1000000000ULL;

  const auto lc_state = meta.getLaneChangeState();
  const auto lc_dir = meta.getLaneChangeDirection();
  const bool changing = lc_state == LCS::LANE_CHANGE_STARTING || lc_state == LCS::LANE_CHANGE_FINISHING;
  const bool armed = lc_state == LCS::PRE_LANE_CHANGE;
  const int hold_reason = eq_lc ? fp_model.getEquinoxLaneChangeHoldReason() : 0;

  const bool fresh = ndaFresh(fpsm);
  const auto &navi = fpsm["equinoxNavi"].getEquinoxNavi();
  const QString atc = fresh ? QString::fromUtf8(navi.getAtcType().cStr()) : QString();
  const bool atc_lane = (atc.startsWith("fork ") || atc.startsWith("atc ") || atc.startsWith("turn ")) &&
                        !atc.contains("prepare");

  int low_kph = toggles.value(QLatin1String("equinox_lane_change_low_speed")).toInt();
  if (low_kph != 40 && low_kph != 50 && low_kph != 60) low_kph = 30;

  // The blinker as a turn signal: 회전 중 follows the turn desire actually
  // handed to the model (none in turn shadow), re-pulsed, so held 600 ms.
  constexpr double TURN_DESIRE_HOLD_MS = 600.;
  const bool engaged = s.status == STATUS_ENGAGED || s.status == STATUS_TRAFFIC_MODE_ENABLED;
  const int desire = eq_lc ? fp_model.getEquinoxDesire() : 0;
  const double now_ms = millis_since_boot();
  if (engaged && (desire == static_cast<int>(cereal::Desire::TURN_LEFT) ||
                  desire == static_cast<int>(cereal::Desire::TURN_RIGHT))) {
    turn_desire_t_ = now_ms;
  }
  const bool turning = engaged && now_ms - turn_desire_t_ <= TURN_DESIRE_HOLD_MS;
  bool turn_wait = false;
  if (engaged && !turning && !changing && fresh) {
    const bool left_on = car_state.getLeftBlinker();
    const float dist = navi.getXDistToTurn();
    turn_wait = ((left_on && (atc.startsWith("atc left") || atc.startsWith("turn left"))) ||
                 (!left_on && (atc.startsWith("atc right") || atc.startsWith("turn right")))) &&
                dist > 0.f && dist <= 500.f;
  }

  QString text;
  int st = 0;
  if (changing) {
    // The green box below says 차선을 변경합니다: the label only while that alert is hidden (alerts.cc, hide_alerts)
    st = 2;
    if (toggles.value(QLatin1String("hide_alerts")).toBool()) text = "차선변경 중";
  } else if (turning || turn_wait) {
    // LKAS drops under 10 km/h and comes back above 12
    if (car_state.getVEgo() < 10 / 3.6f) turn_slow_ = true;
    else if (car_state.getVEgo() > 12 / 3.6f) turn_slow_ = false;
    if (turn_slow_) {
      st = 3;
      text = "직접 회전";
    } else if (turning) {
      st = 2;
      text = "회전 중";
    } else if (eq_lc && fp_model.getEquinoxTurnAutoReady()) {
      st = 1;
      text = "회전 자동 시작";
    } else {
      st = 3;
      text = "직접 회전";
    }
  } else if (armed && lc_dir == LCD::NONE) {
    // A change just finished with the blinker still on: a push starts nothing
    // until the blinker goes off and on again, so say nothing
  } else if (armed && (hold_reason == 1 ||
                       (lc_dir == LCD::LEFT ? car_state.getLeftBlindspot()
                                            : lc_dir == LCD::RIGHT && car_state.getRightBlindspot()))) {
    st = 3;
    text = "옆 차 대기";
  } else if (armed && hold_reason == 2) {
    st = 3;
    text = "공간 없음";
  } else if (armed) {
    if (eq_lc && fp_model.getEquinoxAutoLaneChangePending()) {
      st = 4;
      text = "자동 대기";
    } else {
      // Near a turn (100 m) or fork (60 m) point no change starts at all
      bool near_point = false;
      if (fresh) {
        const float dist = navi.getXDistToTurn();
        const bool fork = atc.startsWith("fork left") || atc.startsWith("fork right");
        const bool turn = atc.startsWith("turn left") || atc.startsWith("turn right") ||
                          atc.startsWith("atc left") || atc.startsWith("atc right");
        near_point = dist > 0.f && ((fork && dist <= 60.f) || (turn && dist <= 100.f));
      }
      text = (atc_lane || near_point) ? "직접 변경" : "핸들 밀기";
    }
  } else {
    // Not arming: not engaged, or under 10 km/h (LANE_CHANGE_SPEED_MIN). The
    // hint names the speed the car moves across by itself from.
    if (engaged && car_state.getVEgo() < 10 / 3.6f) {
      const bool auto_lc = toggles.value(QLatin1String("nudgeless")).toBool();
      const int kph = atc_lane ? 15 : (auto_lc ? low_kph : 10);
      text = QString("%1km/h+").arg(kph);
    }
  }
  if (label) *label = text;
  return st;
}
