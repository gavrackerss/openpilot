#pragma once

#include <string>
#include <vector>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::vector<std::string> serials);

class PandaSafety {
public:
  PandaSafety(const std::vector<Panda *> &pandas) : pandas_(pandas) {}
  void configureSafetyMode(bool is_onroad);
  void observePandaStates(bool is_onroad, bool engaged, const std::vector<health_t> &panda_states);

private:
  void updateMultiplexingMode();
  std::string fetchCarParams();
  void setSafetyMode(const std::string &params_string);

  static constexpr int SAFETY_RECOVERY_HEALTHY_SAMPLES = 5;

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool recovery_pending_ = false;
  int recovery_healthy_samples_ = 0;
  bool prev_obd_multiplexing_ = false;
  std::vector<cereal::CarParams::SafetyModel> expected_safety_models_;
  std::vector<uint16_t> expected_safety_params_;
  std::vector<Panda *> pandas_;
  Params params_;
};
