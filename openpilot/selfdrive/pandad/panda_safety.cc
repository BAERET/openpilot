#include "selfdrive/pandad/pandad.h"
#include "cereal/messaging/messaging.h"
#include "common/swaglog.h"
#include "common/timing.h"

namespace {

// Hyundai/Kia classic-CAN cars with a camera harness: closing the relay while
// Panda cannot receive bus 2 drops LKAS11/SCC11/SCC12/FCA11 from the car bus and
// latches stock SCC/FCA warnings until the next ignition cycle. CAN-FD Hyundai
// and radar-based cars must not wait after CI.init may have disabled an ECU.
bool bus2_gate_required(cereal::CarParams::SafetyModel safety_model, uint16_t safety_param) {
  const bool hyundai_classic = (safety_model == cereal::CarParams::SafetyModel::HYUNDAI) ||
                               (safety_model == cereal::CarParams::SafetyModel::HYUNDAI_LEGACY);
  // HyundaiSafetyFlags.LONG and CAMERA_SCC, as consumed by safety_hyundai_common.h.
  constexpr uint16_t camera_long = 4U | 8U;
  return hyundai_classic && (safety_param & camera_long) == camera_long;
}

}  // namespace

void PandaSafety::configureSafetyMode(bool is_onroad) {
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      if (!bus2_.waiting()) {
        LOGW("got %lu bytes CarParams", car_params.size());
      }
      safety_configured_ = setSafetyMode(car_params);
    }
  } else if (!is_onroad) {
    std::vector<std::string> lines;
    bus2_.cancel_wait(millis_since_boot() / 1000.0, &lines);
    logBus2(lines);
    initialized_ = false;
    safety_configured_ = false;
    log_once_ = false;
  }
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to ELM327 without OBD multiplexing for initial fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    for (Panda *panda : pandas_) {
      panda->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    }
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    for (size_t i = 0; i < pandas_.size(); ++i) {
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

void PandaSafety::updateBus2(const bus2::Sample &sample, bool is_onroad) {
  std::vector<std::string> lines;
  bus2_.update(sample, is_onroad, &lines);
  logBus2(lines);
}

void PandaSafety::logBus2(const std::vector<std::string> &lines) {
  for (const std::string &line : lines) {
    LOGW("%s", line.c_str());
  }
}

bool PandaSafety::setSafetyMode(const std::string &params_string) {
  AlignedBuffer aligned_buf;
  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string.data(), params_string.size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();

  // Keep every Panda in its current relay-open mode until the internal Panda's
  // camera bus is healthy. Retried at the caller's 10 Hz cadence.
  if (safety_configs.size() > 0) {
    const bool required = bus2_gate_required(safety_configs[0].getSafetyModel(), safety_configs[0].getSafetyParam());
    std::vector<std::string> lines;
    const bool allowed = bus2_.allow_safety(required, millis_since_boot() / 1000.0, &lines);
    logBus2(lines);
    if (!allowed) {
      return false;
    }
  }

  for (size_t i = 0; i < pandas_.size(); ++i) {
    // Default additional pandas to SILENT if CarParams has no matching config.
    cereal::CarParams::SafetyModel safety_model = cereal::CarParams::SafetyModel::SILENT;
    uint16_t safety_param = 0U;
    if (i < safety_configs.size()) {
      safety_model = safety_configs[i].getSafetyModel();
      safety_param = safety_configs[i].getSafetyParam();
    }

    LOGW("Panda %zu: setting safety model: %d, param: %d, alternative experience: %d", i, (int)safety_model, safety_param, alternative_experience);
    pandas_[i]->set_alternative_experience(alternative_experience);
    pandas_[i]->set_safety_model(safety_model, safety_param);
  }
  return true;
}
