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
  d.apply_kph = frogpilot_plan.getVCruise() * (float)MS_TO_KPH;

  // Tiles
  d.pedal_out = actuators_output.getGas();
  d.steer_out = std::min(1.0f, std::abs(actuators_output.getTorque()));
  d.gas_pressed = car_state.getGasPressed();
  d.brake_pressed = car_state.getBrakePressed();
  d.engaged = selfdrive_state.getEnabled();
  d.launch_active = frogpilot_plan.getEquinoxLaunchActive();
  d.long_active = car_control.getLongActive();
  d.lat_active = car_control.getLatActive();
  d.t_follow = frogpilot_plan.getTFollow();
  d.personality = std::clamp(static_cast<int>(selfdrive_state.getPersonality()), 0, 2);
  d.pedal_level_setting = toggles.value(QLatin1String("equinox_pedal_level")).toInt(1);
  d.pedal_level_live = frogpilot_plan.getEquinoxPedalLevel();
  d.launch_boost = toggles.value(QLatin1String("equinox_launch_boost")).toBool();

  // Wheel
  d.steering_angle = car_state.getSteeringAngleDeg();
  d.steering_pressed = car_state.getSteeringPressed();

  // TmapNDA
  const auto &navi = fpsm["equinoxNavi"].getEquinoxNavi();
  const float packet_age = navi.getLastPacketAgeS();
  d.nda_fresh = fpsm.rcv_frame("equinoxNavi") > 0 &&
                nanos_since_boot() - fpsm.rcv_time("equinoxNavi") <= NDA_MSG_TIMEOUT_NS &&
                packet_age >= 0.0f && packet_age < NDA_LINK_TIMEOUT_S;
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
  } else {
    d.nda_active = 0;
    d.is_highway = false;
    d.road_limit = d.cam_type = d.cam_limit = d.cam_dist = d.sec_limit = d.sec_dist = d.bump_dist = 0;
  }

  const float slc_limit = frogpilot_plan.getSlcSpeedLimit();
  d.slc_limit_kph = slc_limit > 0.0f ? static_cast<int>(std::lround(slc_limit * MS_TO_KPH)) : 0;

  // Lead
  const auto &lead_one = sm["radarState"].getRadarState().getLeadOne();
  d.lead_status = lead_one.getStatus();
  d.lead_d = lead_one.getDRel();
  d.lead_v = lead_one.getVLead();
  const auto &leads = sm["modelV2"].getModelV2().getLeadsV3();
  d.model_lead = leads.size() > 0 && leads[0].getProb() > 0.5f && leads[0].getX().size() > 0 && leads[0].getV().size() > 0;
  d.model_lead_d = d.model_lead ? leads[0].getX()[0] : 0.0f;
  d.model_lead_v = d.model_lead ? leads[0].getV()[0] : 0.0f;
}
