#pragma once

#include <string>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::string serial);

// Equinox custom: with always on lateral, the panda also sounds its siren when openpilot goes away while it only steers.
// Not while the panda still has controls allowed: then it has to notice that openpilot is not engaged.
inline bool equinox_heartbeat_engaged(bool engaged, bool always_on_lateral, bool controls_allowed) {
  return engaged || (always_on_lateral && !controls_allowed);
}

class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  void configureSafetyMode(bool is_onroad);

private:
  void updateMultiplexingMode();
  std::string fetchCarParams();
  void setSafetyMode(const std::string &params_string);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  Panda *panda_;
  Params params_;
};
