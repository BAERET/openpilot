#pragma once

// Camera-bus (logical bus 2) health gate and telemetry for relay-harness cars.
//
// With the harness relay open, the camera bus is wired straight to the car bus,
// so a healthy Panda must receive the same traffic on logical buses 0 and 2.
// Closing the relay while Panda cannot receive bus 2 cuts the camera's frames
// off from the car and latches stock SCC/FCA warnings until the next ignition
// cycle. pandad uses this gate to keep the relay open (stock behaviour) until
// bus 2 has been demonstrably healthy for a full window.
//
// Pure logic only: no Panda, Params or logging dependencies, so it can be tested
// natively. Callers pass host-monotonic sample times and receive log lines.

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

namespace bus2 {

constexpr double WINDOW_S = 2.0;          // healthy evidence required before closing the relay
constexpr double MAX_SAMPLE_GAP_S = 0.5;  // older evidence is not continuous
constexpr double MAX_TEMPLATE_AGE_S = 0.15;  // oldest of LKAS11/SCC11/SCC12, host boot clock
constexpr double WAIT_LOG_INTERVAL_S = 10.0;
constexpr double TRANSITION_LOG_INTERVAL_S = 1.0;
constexpr size_t MAX_SAMPLES = 64;

// cereal::PandaState::HarnessStatus values
constexpr uint8_t HARNESS_NOT_CONNECTED = 0;
constexpr uint8_t HARNESS_NORMAL = 1;
constexpr uint8_t HARNESS_FLIPPED = 2;

struct CoreHealth {
  uint32_t rx = 0;
  uint32_t errors = 0;
  bool error_passive = false;
  bool bus_off = false;
  uint8_t rec = 0;
  uint8_t tec = 0;
  uint8_t last_error = 0;
};

// Panda can state is indexed by physical FDCAN core. A flipped harness swaps
// the cores behind logical buses 0 and 2 (see can_set_orientation()).
inline int core_for_bus(uint8_t harness, int bus) {
  if (harness == HARNESS_FLIPPED && (bus == 0 || bus == 2)) {
    return 2 - bus;
  }
  return bus;
}

struct Sample {
  double t = 0.0;       // host monotonic seconds
  double camera_template_t = 0.0;  // zero when card has no complete, valid camera input
  uint32_t uptime = 0;  // Panda uptime seconds
  uint8_t harness = HARNESS_NOT_CONNECTED;
  CoreHealth core[3];

  const CoreHealth &bus(int logical_bus) const { return core[core_for_bus(harness, logical_bus)]; }
};

enum class Reason : uint8_t {
  OK,
  NO_DATA,        // not enough continuous samples yet
  NO_HARNESS,
  ERROR_PASSIVE,
  BUS_OFF,
  RX_ERRORS,
  NO_TEMPLATES,
  NO_RX_BUS2,
  NO_RX_BUS0,     // car bus itself idle: bus 2 cannot be compared against it
};

inline const char *reason_name(Reason r) {
  switch (r) {
    case Reason::OK: return "ok";
    case Reason::NO_DATA: return "no_data";
    case Reason::NO_HARNESS: return "no_harness";
    case Reason::ERROR_PASSIVE: return "error_passive";
    case Reason::BUS_OFF: return "bus_off";
    case Reason::RX_ERRORS: return "rx_errors";
    case Reason::NO_TEMPLATES: return "no_templates";
    case Reason::NO_RX_BUS2: return "no_rx_bus2";
    case Reason::NO_RX_BUS0: return "no_rx_bus0";
  }
  return "unknown";
}

class Monitor {
public:
  // Feed one Panda health sample. onroad: ignition on and openpilot onroad.
  void update(const Sample &s, bool onroad, std::vector<std::string> *logs) {
    if (!samples_.empty()) {
      const Sample &last = samples_.back();
      const bool discontinuous = (onroad != onroad_) || (s.t <= last.t) || (s.t - last.t > MAX_SAMPLE_GAP_S) ||
                                 (s.uptime < last.uptime) || (s.harness != last.harness) ||
                                 counters_went_back(last, s);
      if (discontinuous) {
        samples_.clear();
      }
    }
    samples_.push_back(s);
    while ((samples_.size() > 2 && (samples_.back().t - samples_[1].t) >= WINDOW_S) ||
           samples_.size() > MAX_SAMPLES) {
      samples_.pop_front();
    }
    reason_ = evaluate();

    if (onroad && !onroad_) {
      onroad_start_t_ = s.t;
      first_healthy_logged_ = false;
      reported_reason_ = reason_;
      last_transition_log_t_ = s.t;
      suppressed_transitions_ = 0;
      emit(logs, "bus2_health: onroad start panda_uptime=%u harness=%u state=%s %s",
           s.uptime, s.harness, reason_name(reason_), snapshot().c_str());
    } else if (onroad) {
      if (reason_ == Reason::OK && !first_healthy_logged_) {
        first_healthy_logged_ = true;
        emit(logs, "bus2_health: first healthy %.1fs after onroad start panda_uptime=%u %s",
             s.t - onroad_start_t_, s.uptime, snapshot().c_str());
      }
      log_transition(s.t, logs);
    } else if (onroad_) {
      emit(logs, "bus2_health: offroad after %.1fs state=%s", s.t - onroad_start_t_, reason_name(reason_));
    }
    onroad_ = onroad;
  }

  // Called each time pandad is about to apply the car safety mode. Returns
  // false while the relay must stay open.
  bool allow_safety(bool required, double t, std::vector<std::string> *logs) {
    if (!required) {
      finish_wait(t, "not required", logs);
      return true;
    }
    const Reason current = release_reason(t);
    if (current == Reason::OK) {
      finish_wait(t, "released", logs);
      return true;
    }
    if (!waiting_) {
      waiting_ = true;
      wait_start_t_ = t;
      last_wait_log_t_ = t;
      emit(logs, "bus2_wait: holding car safety mode, relay stays open reason=%s %s",
           reason_name(current), snapshot().c_str());
    } else if (t - last_wait_log_t_ >= WAIT_LOG_INTERVAL_S) {
      last_wait_log_t_ = t;
      emit(logs, "bus2_wait: still waiting %.0fs reason=%s %s",
           t - wait_start_t_, reason_name(current), snapshot().c_str());
    }
    return false;
  }

  void invalidate() {
    samples_.clear();
    reason_ = Reason::NO_DATA;
  }

  // Leaving onroad cancels a pending wait; the next onroad session starts over.
  void cancel_wait(double t, std::vector<std::string> *logs) {
    finish_wait(t, "abandoned (offroad)", logs);
    invalidate();
  }

  bool waiting() const { return waiting_; }
  bool healthy() const { return reason_ == Reason::OK; }
  Reason reason() const { return reason_; }
  bool has_samples() const { return !samples_.empty(); }
  uint8_t harness() const { return samples_.empty() ? HARNESS_NOT_CONNECTED : samples_.back().harness; }

  std::string snapshot() const {
    if (samples_.empty()) {
      return "no_samples";
    }
    const Sample &last = samples_.back();
    const double dt = last.t - samples_.front().t;
    std::string out;
    for (int b : {0, 2}) {
      const CoreHealth &c = last.bus(b);
      const CoreHealth &f = samples_.front().bus(b);
      const double rx_rate = dt > 0 ? (c.rx - f.rx) / dt : 0.0;
      const double err_rate = dt > 0 ? (c.errors - f.errors) / dt : 0.0;
      char buf[192];
      snprintf(buf, sizeof(buf), "%sb%d[ep=%d bo=%d rec=%u tec=%u lec=%u rx=%u rx/s=%.0f err/s=%.0f]",
               out.empty() ? "" : " ", b, c.error_passive, c.bus_off, c.rec, c.tec, c.last_error,
               c.rx, rx_rate, err_rate);
      out += buf;
    }
    return out;
  }

private:
  Reason release_reason(double t) const {
    if (reason_ != Reason::OK) return reason_;
    const Sample &last = samples_.back();
    if (!onroad_ || t < last.t || t - last.t > MAX_SAMPLE_GAP_S) return Reason::NO_DATA;
    if (last.camera_template_t <= 0.0 || last.camera_template_t > t ||
        t - last.camera_template_t > MAX_TEMPLATE_AGE_S) return Reason::NO_TEMPLATES;
    return Reason::OK;
  }

  static bool counters_went_back(const Sample &a, const Sample &b) {
    for (int i = 0; i < 3; i++) {
      if (b.core[i].rx < a.core[i].rx || b.core[i].errors < a.core[i].errors) {
        return true;
      }
    }
    return false;
  }

  Reason evaluate() const {
    const Sample &last = samples_.back();
    if (last.harness != HARNESS_NORMAL && last.harness != HARNESS_FLIPPED) return Reason::NO_HARNESS;
    for (const Sample &s : samples_) {
      if (s.bus(2).bus_off) return Reason::BUS_OFF;
      if (s.bus(2).error_passive) return Reason::ERROR_PASSIVE;
    }
    if (samples_.size() < 2 || (last.t - samples_.front().t) < WINDOW_S - 1e-6) return Reason::NO_DATA;

    // An average below 100 errors/s still admitted a recovering receiver at REC=113.
    if (last.bus(2).rec != 0 || last.bus(2).errors != samples_.front().bus(2).errors) return Reason::RX_ERRORS;
    for (size_t i = 1; i < samples_.size(); i++) {
      if (samples_[i].bus(0).rx <= samples_[i - 1].bus(0).rx) return Reason::NO_RX_BUS0;
      if (samples_[i].bus(2).rx <= samples_[i - 1].bus(2).rx) return Reason::NO_RX_BUS2;
    }
    return Reason::OK;
  }

  void log_transition(double t, std::vector<std::string> *logs) {
    // Only OK <-> fault changes count; reason churn within a fault is summarised in the snapshot.
    // NO_DATA is a gap in pandad's own sampling (e.g. an SPI stall), not a bus 2 state.
    if (reason_ == Reason::NO_DATA) {
      return;
    }
    const bool was_ok = reported_reason_ == Reason::OK;
    const bool is_ok = reason_ == Reason::OK;
    if (was_ok == is_ok) {
      return;
    }
    if (t - last_transition_log_t_ < TRANSITION_LOG_INTERVAL_S) {
      suppressed_transitions_++;
      return;
    }
    emit(logs, "bus2_health: %s -> %s at %.1fs after onroad start suppressed=%u %s",
         reason_name(reported_reason_), reason_name(reason_), t - onroad_start_t_,
         suppressed_transitions_, snapshot().c_str());
    reported_reason_ = reason_;
    last_transition_log_t_ = t;
    suppressed_transitions_ = 0;
  }

  void finish_wait(double t, const char *how, std::vector<std::string> *logs) {
    if (waiting_) {
      emit(logs, "bus2_wait: %s after %.1fs %s", how, t - wait_start_t_, snapshot().c_str());
      waiting_ = false;
    }
  }

  __attribute__((format(printf, 2, 3)))
  static void emit(std::vector<std::string> *logs, const char *fmt, ...) {
    if (logs == nullptr) return;
    char buf[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    logs->emplace_back(buf);
  }

  std::deque<Sample> samples_;
  Reason reason_ = Reason::NO_DATA;
  Reason reported_reason_ = Reason::NO_DATA;

  bool onroad_ = false;
  double onroad_start_t_ = 0.0;
  bool first_healthy_logged_ = false;
  double last_transition_log_t_ = 0.0;
  uint32_t suppressed_transitions_ = 0;

  bool waiting_ = false;
  double wait_start_t_ = 0.0;
  double last_wait_log_t_ = 0.0;
};

}  // namespace bus2
