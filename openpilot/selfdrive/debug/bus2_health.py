"""Shared helpers for the bus 2 (camera bus) debug tools.

pandaStates canState0/1/2 are indexed by physical FDCAN core, not logical bus.
A flipped harness swaps the cores behind logical buses 0 and 2, matching
Panda's can_set_orientation() and pandad's bus2_gate.h.
"""
from dataclasses import dataclass


def core_for_bus(harness: str, bus: int) -> int:
  if harness == 'flipped' and bus in (0, 2):
    return 2 - bus
  return bus


@dataclass(frozen=True)
class BusSample:
  rx: int
  errors: int
  error_passive: bool
  bus_off: bool
  rec: int
  tec: int
  lec: str


def bus_sample(panda_state, bus: int) -> BusSample:
  core = core_for_bus(str(panda_state.harnessStatus), bus)
  c = getattr(panda_state, f'canState{core}')
  return BusSample(c.totalRxCnt, c.totalErrorCnt, c.errorPassive, c.busOff,
                   c.receiveErrorCnt, c.transmitErrorCnt, str(c.lastError))


def rate(cur: int, prev: int, dt: float) -> float:
  if dt <= 0 or cur < prev:
    return float('nan')
  return (cur - prev) / dt


def classify(b0: BusSample, b2: BusSample, prev_b0: BusSample | None, prev_b2: BusSample | None, dt: float) -> str:
  """One-sample bus 2 status; pandad's gate additionally requires a 2 s window."""
  if b2.bus_off:
    return 'bus_off'
  if b2.error_passive:
    return 'error_passive'
  if prev_b0 is None or prev_b2 is None or dt <= 0:
    return 'no_data'
  if b2.errors < prev_b2.errors or b0.rx < prev_b0.rx or b2.rx < prev_b2.rx:
    return 'no_data'
  if b2.errors > prev_b2.errors or b2.rec:
    return 'rx_errors'
  b0_rx = b0.rx > prev_b0.rx
  b2_rx = b2.rx > prev_b2.rx
  if not b0_rx and not b2_rx:
    return 'idle'
  if not b2_rx:
    return 'no_rx_bus2'
  if not b0_rx:
    return 'no_rx_bus0'
  return 'ok'


def fmt_bus(name: str, cur: BusSample, prev: BusSample | None, dt: float) -> str:
  rx_s = rate(cur.rx, prev.rx, dt) if prev else float('nan')
  err_s = rate(cur.errors, prev.errors, dt) if prev else float('nan')
  fields = [f"ep={int(cur.error_passive)}", f"bo={int(cur.bus_off)}", f"rec={cur.rec:3d}", f"tec={cur.tec:3d}",
            f"lec={cur.lec:<8}", f"rx/s={rx_s:6.0f}", f"err/s={err_s:7.0f}"]
  return f"{name}[{' '.join(fields)}]"
