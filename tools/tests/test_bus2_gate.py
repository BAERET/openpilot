"""Native control-flow tests for pandad's bus 2 relay gate (selfdrive/pandad/bus2_gate.h).

These exercise the pure decision/telemetry logic with synthetic Panda health
samples. They are not Panda, harness or vehicle validation.
CXX can select a native compiler, e.g. 'zig c++'.
"""
import os
from pathlib import Path
import re
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[2]
PANDAD = ROOT / "openpilot/selfdrive/pandad"

TEST_SOURCE = r'''
#undef NDEBUG
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include "bus2_gate.h"

using bus2::Monitor;
using bus2::Reason;
using bus2::Sample;

struct Feed {
  double t = 0.0;
  uint32_t uptime = 100;
  uint8_t harness = bus2::HARNESS_NORMAL;
  uint32_t rx[3] = {0, 0, 0};
  uint32_t err[3] = {0, 0, 0};
  bool ep[3] = {false, false, false};
  bool bo[3] = {false, false, false};

  Sample step(double dt, uint32_t drx0, uint32_t drx2, uint32_t derr2 = 0, bool ep2 = false) {
    t += dt;
    const int c0 = bus2::core_for_bus(harness, 0), c2 = bus2::core_for_bus(harness, 2);
    rx[c0] += drx0; rx[c2] += drx2; err[c2] += derr2; ep[c2] = ep2;
    Sample s;
    s.t = t; s.camera_template_t = t; s.uptime = uptime + (uint32_t)t; s.harness = harness;
    for (int i = 0; i < 3; i++) {
      s.core[i].rx = rx[i]; s.core[i].errors = err[i];
      s.core[i].error_passive = ep[i]; s.core[i].bus_off = bo[i];
      s.core[i].rec = ep[i] ? 127 : 0;
    }
    return s;
  }
};

static bool has(const std::vector<std::string> &logs, const char *needle) {
  for (const auto &l : logs) if (l.find(needle) != std::string::npos) return true;
  return false;
}

static void healthy_mirror_needs_full_window() {
  Monitor m; Feed f; std::vector<std::string> logs;
  m.update(f.step(0.1, 50, 50), true, &logs);
  assert(m.reason() == Reason::NO_DATA);
  assert(!m.allow_safety(true, f.t, &logs) && m.waiting());
  assert(has(logs, "bus2_wait: holding car safety mode") && has(logs, "reason=no_data"));
  for (int i = 0; i < 18; i++) m.update(f.step(0.1, 50, 50), true, &logs);  // span 1.8 s
  assert(m.reason() == Reason::NO_DATA);
  m.update(f.step(0.1, 50, 50), true, &logs);
  m.update(f.step(0.1, 50, 50), true, &logs);  // span >= 2.0 s
  assert(m.reason() == Reason::OK && m.healthy());
  assert(has(logs, "bus2_health: first healthy"));
  assert(m.allow_safety(true, f.t, &logs) && !m.waiting());
  assert(has(logs, "bus2_wait: released after"));
}

static void rlog_like_fault_waits_until_clean_window() {
  // 00000619: error passive, ~20k errors/s, no frames received on bus 2.
  Monitor m; Feed f; std::vector<std::string> logs;
  for (int i = 0; i < 30; i++) m.update(f.step(0.1, 50, 0, 2000, true), true, &logs);
  assert(m.reason() == Reason::ERROR_PASSIVE);
  assert(!m.allow_safety(true, f.t, &logs));
  for (int i = 0; i < 120; i++) {
    m.update(f.step(0.1, 50, 0, 2000, true), true, &logs);
    assert(!m.allow_safety(true, f.t, &logs));
  }
  assert(has(logs, "bus2_wait: still waiting") && has(logs, "reason=error_passive"));
  // Recovery: one clean sample is not enough, the whole window must be clean.
  m.update(f.step(0.1, 50, 50, 0, false), true, &logs);
  assert(!m.healthy() && !m.allow_safety(true, f.t, &logs));
  for (int i = 0; i < 19; i++) m.update(f.step(0.1, 50, 50), true, &logs);
  assert(!m.healthy());  // EP sample still inside the window
  m.update(f.step(0.1, 50, 50), true, &logs);
  m.update(f.step(0.1, 50, 50), true, &logs);
  assert(m.healthy() && m.allow_safety(true, f.t, &logs));
  assert(has(logs, "bus2_wait: released after"));
}

static void flicker_during_recovery_keeps_waiting() {
  Monitor m; Feed f; std::vector<std::string> logs;
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), true, &logs);
  assert(m.healthy());
  m.update(f.step(0.1, 50, 50, 0, true), true, &logs);  // one error-passive sample
  assert(m.reason() == Reason::ERROR_PASSIVE && !m.allow_safety(true, f.t, &logs));
}

static void silent_or_noisy_bus2_is_unhealthy() {
  {
    Monitor m; Feed f;
    for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 0), false, nullptr);
    assert(m.reason() == Reason::NO_RX_BUS2);
  }
  {
    Monitor m; Feed f;
    for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50, 20), false, nullptr);  // 200 errors/s
    assert(m.reason() == Reason::RX_ERRORS);
  }
  {
    Monitor m; Feed f;
    for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50, 5), true, nullptr);
    assert(m.reason() == Reason::RX_ERRORS);  // even below the old 100/s threshold
  }
  {
    Monitor m; Feed f;
    for (int i = 0; i < 25; i++) m.update(f.step(0.1, 0, 0), false, nullptr);
    assert(m.reason() == Reason::NO_RX_BUS0);
  }
  {
    Monitor m; Feed f; f.bo[2] = true;
    for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), false, nullptr);
    assert(m.reason() == Reason::BUS_OFF);
  }
}

static void release_requires_fresh_camera_and_panda_data() {
  Monitor m; Feed f; std::vector<std::string> logs;
  for (int i = 0; i < 30; i++) {
    Sample s = f.step(0.1, 50, 50);
    s.camera_template_t = 0;
    m.update(s, true, &logs);
  }
  assert(m.healthy() && !m.allow_safety(true, f.t, &logs));
  assert(has(logs, "reason=no_templates"));
  for (double offset : {-0.2, 0.1}) {
    Sample s = f.step(0.1, 50, 50);
    s.camera_template_t += offset;
    m.update(s, true, nullptr);
    assert(!m.allow_safety(true, f.t, nullptr));
  }
  Sample s = f.step(0.1, 50, 50);
  s.core[2].rec = 113;
  m.update(s, true, nullptr);
  assert(!m.allow_safety(true, f.t, nullptr));
  m.update(f.step(0.1, 50, 50), true, nullptr);
  assert(!m.allow_safety(true, f.t + 0.6, nullptr));
  m.invalidate();
  assert(!m.allow_safety(true, f.t, nullptr));
  m.update(f.step(0.1, 50, 50), true, nullptr);
  assert(!m.allow_safety(true, f.t, nullptr));
  for (int i = 0; i < 22; i++) m.update(f.step(0.1, 50, 50), true, nullptr);
  assert(m.allow_safety(true, f.t, nullptr));
  m.cancel_wait(f.t, nullptr);
  assert(!m.allow_safety(true, f.t, nullptr));
}

static void flipped_harness_maps_logical_buses() {
  assert(bus2::core_for_bus(bus2::HARNESS_FLIPPED, 2) == 0);
  assert(bus2::core_for_bus(bus2::HARNESS_FLIPPED, 0) == 2);
  assert(bus2::core_for_bus(bus2::HARNESS_FLIPPED, 1) == 1);
  assert(bus2::core_for_bus(bus2::HARNESS_NORMAL, 2) == 2);
  Monitor m; Feed f; f.harness = bus2::HARNESS_FLIPPED;
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 0, 2000, true), false, nullptr);
  assert(f.ep[0] && !f.ep[2]);  // fault lands on physical core 0
  assert(m.reason() == Reason::ERROR_PASSIVE);
}

static void discontinuities_restart_the_window() {
  Monitor m; Feed f;
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), false, nullptr);
  assert(m.healthy());
  m.update(f.step(0.6, 50, 50), false, nullptr);  // sample gap
  assert(m.reason() == Reason::NO_DATA);
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), false, nullptr);
  assert(m.healthy());
  f.uptime = 0; f.t += 0;  // Panda reset: uptime goes back
  m.update(f.step(0.1, 50, 50), false, nullptr);
  assert(m.reason() == Reason::NO_DATA);
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), false, nullptr);
  f.rx[2] = 0;  // counters reset
  m.update(f.step(0.1, 50, 50), false, nullptr);
  assert(m.reason() == Reason::NO_DATA);
}

static void harness_and_requirement() {
  Monitor m; Feed f; f.harness = bus2::HARNESS_NOT_CONNECTED;
  assert(!m.has_samples());
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), false, nullptr);
  assert(m.has_samples() && m.harness() == bus2::HARNESS_NOT_CONNECTED);
  assert(m.reason() == Reason::NO_HARNESS);
  std::vector<std::string> logs;
  assert(m.allow_safety(false, f.t, &logs) && logs.empty());
  // A wait that stops being required ends with a log line.
  Monitor w; Feed g;
  w.update(g.step(0.1, 50, 0), true, nullptr);
  assert(!w.allow_safety(true, g.t, &logs));
  assert(w.allow_safety(false, g.t + 1, &logs) && !w.waiting());
  assert(has(logs, "bus2_wait: not required after"));
}

static void offroad_cancels_wait() {
  Monitor m; Feed f; std::vector<std::string> logs;
  m.update(f.step(0.1, 50, 0), true, &logs);
  assert(!m.allow_safety(true, f.t, &logs));
  m.cancel_wait(f.t + 5, &logs);
  assert(!m.waiting() && has(logs, "bus2_wait: abandoned (offroad) after 5.0s"));
  logs.clear();
  m.cancel_wait(f.t + 6, &logs);
  assert(logs.empty());
}

static void telemetry_is_bounded() {
  Monitor m; Feed f; std::vector<std::string> logs;
  m.update(f.step(0.1, 50, 50), true, &logs);
  assert(logs.size() == 1 && has(logs, "bus2_health: onroad start panda_uptime=100 harness=1"));
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), true, &logs);
  assert(has(logs, "first healthy 2.0s after onroad start"));
  // 10 Hz flapping for 3 s produces at most a few transition lines.
  const size_t before = logs.size();
  for (int i = 0; i < 30; i++) m.update(f.step(0.1, 50, 50, 0, i % 2 == 0), true, &logs);
  const size_t lines = logs.size() - before;
  assert(lines >= 1 && lines <= 4);
  assert(has(logs, "suppressed="));
  for (int i = 0; i < 30; i++) m.update(f.step(0.1, 50, 50), true, &logs);
  assert(m.healthy());
  // A pandad sampling gap is not a bus 2 transition.
  const size_t before_gap = logs.size();
  m.update(f.step(0.7, 50, 50), true, &logs);
  assert(m.reason() == Reason::NO_DATA);
  for (int i = 0; i < 25; i++) m.update(f.step(0.1, 50, 50), true, &logs);
  assert(m.healthy() && logs.size() == before_gap);
  m.update(f.step(0.1, 50, 50), false, &logs);
  assert(has(logs, "bus2_health: offroad after"));
  const size_t offroad = logs.size();
  for (int i = 0; i < 30; i++) m.update(f.step(0.1, 50, 50, 0, i % 2 == 0), false, &logs);
  assert(logs.size() == offroad);  // no telemetry while offroad
}

int main() {
  healthy_mirror_needs_full_window();
  rlog_like_fault_waits_until_clean_window();
  flicker_during_recovery_keeps_waiting();
  silent_or_noisy_bus2_is_unhealthy();
  release_requires_fresh_camera_and_panda_data();
  flipped_harness_maps_logical_buses();
  discontinuities_restart_the_window();
  harness_and_requirement();
  offroad_cancels_wait();
  telemetry_is_bounded();
  puts("bus2 gate ok");
  return 0;
}
'''


def test_bus2_gate_native(tmp_path):
  source = tmp_path / "test_bus2_gate.cc"
  executable = tmp_path / "test_bus2_gate"
  source.write_text(TEST_SOURCE, encoding="utf-8")
  compiler = shlex.split(os.environ.get("CXX", "c++"))
  subprocess.run([*compiler, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wshadow", "-Wformat=2", "-Werror",
                  f"-I{PANDAD}", str(source), "-o", str(executable)], check=True)
  result = subprocess.run([str(executable)], check=True, timeout=10, capture_output=True, text=True)
  assert "bus2 gate ok" in result.stdout


def test_gate_scope_is_hyundai_classic_can_only():
  source = (PANDAD / "panda_safety.cc").read_text(encoding="utf-8")
  body = source[source.index("bool bus2_gate_required"):]
  body = body[:body.index("\n}\n")]
  models = set(re.findall(r"SafetyModel::(\w+)", body))
  assert models == {"HYUNDAI", "HYUNDAI_LEGACY"}
  assert "camera_long = 4U | 8U" in body and "(safety_param & camera_long) == camera_long" in body
  assert "harness()" not in body  # a transient NC reading cannot bypass a required wait
  # The gate runs before any Panda receives the car safety mode.
  setter = source[source.index("bool PandaSafety::setSafetyMode"):]
  assert setter.index("allow_safety") < setter.index("set_safety_model")
  assert "safety_configured_ = setSafetyMode(car_params);" in source


def test_pandad_publishes_wait_only_for_internal_panda():
  source = (PANDAD / "pandad.cc").read_text(encoding="utf-8")
  block = source[source.index("if (i == 0) {"):]
  block = block[:block.index("auto cs = ")]
  assert "ps.setSafetyWaitingForBus2(bus2_waiting);" in block
  assert "panda_safety.bus2Waiting()" in source
