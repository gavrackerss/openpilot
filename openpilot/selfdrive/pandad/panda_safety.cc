#include "selfdrive/pandad/pandad.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"

void PandaSafety::configureSafetyMode(bool is_onroad) {
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      LOGW("got %lu bytes CarParams", car_params.size());
      setSafetyMode(car_params);
      safety_configured_ = true;
      recovery_pending_ = false;
      recovery_healthy_samples_ = 0;
    }
  } else if (!is_onroad) {
    initialized_ = false;
    safety_configured_ = false;
    recovery_pending_ = false;
    recovery_healthy_samples_ = 0;
    expected_safety_models_.clear();
    expected_safety_params_.clear();
    log_once_ = false;
  }
}

void PandaSafety::observePandaStates(bool is_onroad, bool engaged, const std::vector<health_t> &panda_states) {
  if (!is_onroad || !safety_configured_ ||
      panda_states.size() != pandas_.size() ||
      panda_states.size() != expected_safety_models_.size()) {
    recovery_pending_ = false;
    recovery_healthy_samples_ = 0;
    return;
  }

  bool fail_safe_mismatch = false;
  bool heartbeat_lost = false;
  bool all_comms_healthy = true;
  int affected_panda = -1;

  for (size_t i = 0; i < panda_states.size(); ++i) {
    const auto expected = expected_safety_models_[i];
    const auto actual = cereal::CarParams::SafetyModel(panda_states[i].safety_mode_pkt);
    const bool expected_fail_safe = expected == cereal::CarParams::SafetyModel::SILENT ||
                                    expected == cereal::CarParams::SafetyModel::NO_OUTPUT;
    const bool actual_fail_safe = actual == cereal::CarParams::SafetyModel::SILENT ||
                                  actual == cereal::CarParams::SafetyModel::NO_OUTPUT;

    if (!expected_fail_safe && actual_fail_safe) {
      fail_safe_mismatch = true;
      if (affected_panda < 0) {
        affected_panda = (int)i;
      }
    }

    heartbeat_lost |= (panda_states[i].flags_pkt & HEALTH_FLAG_HEARTBEAT_LOST) != 0U;
    all_comms_healthy &= pandas_[i]->comms_healthy() && panda_states[i].faults_pkt == 0U;
  }

  if (!fail_safe_mismatch) {
    recovery_pending_ = false;
    recovery_healthy_samples_ = 0;
    return;
  }

  if (!recovery_pending_) {
    LOGW("Panda %d unexpectedly entered fail-safe safety mode; waiting for stable comms before recovery",
         affected_panda);
  }
  recovery_pending_ = true;

  // Never restore a configured safety model while openpilot still considers itself engaged,
  // while Panda is reporting a lost heartbeat, or while USB/SPI communication is unhealthy.
  // The firmware fail-safe remains authoritative until all three conditions are clear.
  if (engaged || heartbeat_lost || !all_comms_healthy) {
    recovery_healthy_samples_ = 0;
    return;
  }

  recovery_healthy_samples_++;
  if (recovery_healthy_samples_ >= SAFETY_RECOVERY_HEALTHY_SAMPLES) {
    LOGW("Panda %d fail-safe condition cleared for %d consecutive samples; reapplying configured safety model %d param %d",
         affected_panda, recovery_healthy_samples_, (int)expected_safety_models_[affected_panda],
         (int)expected_safety_params_[affected_panda]);
    // Reuse the normal validated CarParams path on the next configureSafetyMode() call.
    // This restores the safety model only; controls_allowed remains false and the driver
    // must explicitly re-engage openpilot.
    safety_configured_ = false;
    recovery_pending_ = false;
    recovery_healthy_samples_ = 0;
  }
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to ELM327 without OBD multiplexing for initial fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    for (int i = 0; i < pandas_.size(); ++i) {
      pandas_[i]->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    }
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    for (int i = 0; i < pandas_.size(); ++i) {
      const uint16_t safety_param = (i > 0 || !obd_multiplexing_requested) ? 1U : 0U;
      pandas_[i]->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param);
    }
    prev_obd_multiplexing_ = obd_multiplexing_requested;
    params_.putBool("ObdMultiplexingChanged", true);
  }
}

std::string PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }
  return params_.get("CarParams");
}

void PandaSafety::setSafetyMode(const std::string &params_string) {
  AlignedBuffer aligned_buf;
  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string.data(), params_string.size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();

  expected_safety_models_.clear();
  expected_safety_params_.clear();
  expected_safety_models_.reserve(pandas_.size());
  expected_safety_params_.reserve(pandas_.size());

  for (int i = 0; i < pandas_.size(); ++i) {
    // Default to SILENT safety model if not specified
    cereal::CarParams::SafetyModel safety_model = cereal::CarParams::SafetyModel::SILENT;
    uint16_t safety_param = 0U;
    if (i < safety_configs.size()) {
      safety_model = safety_configs[i].getSafetyModel();
      safety_param = safety_configs[i].getSafetyParam();
    }

    expected_safety_models_.push_back(safety_model);
    expected_safety_params_.push_back(safety_param);

    LOGW("Panda %d: setting safety model: %d, param: %d, alternative experience: %d", i, (int)safety_model, safety_param, alternative_experience);
    pandas_[i]->set_alternative_experience(alternative_experience);
    pandas_[i]->set_safety_model(safety_model, safety_param);
  }
}
