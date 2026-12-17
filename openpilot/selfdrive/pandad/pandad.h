#pragma once

#include <string>
#include <vector>

#include "common/params.h"
#include "selfdrive/pandad/bus2_gate.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::vector<std::string> serials);

class PandaSafety {
public:
  PandaSafety(const std::vector<Panda *> &pandas) : pandas_(pandas) {}
  void configureSafetyMode(bool is_onroad);
  // Feed the internal Panda's health for the bus 2 relay gate and telemetry.
  void updateBus2(const bus2::Sample &sample, bool is_onroad);
  void invalidateBus2() { bus2_.invalidate(); }
  bool bus2Waiting() const { return bus2_.waiting(); }

private:
  void updateMultiplexingMode();
  std::string fetchCarParams();
  bool setSafetyMode(const std::string &params_string);
  void logBus2(const std::vector<std::string> &lines);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  std::vector<Panda *> pandas_;
  Params params_;
  bus2::Monitor bus2_;
};
