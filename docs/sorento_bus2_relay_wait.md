# Bus 2 relay wait (Hyundai/Kia classic CAN)

Personal-fork engineering note. Not a user guide.

## Problem

Sorento UM (classic CAN, CAMERA_SCC, openpilot long, comma 3X). After the comma
side has been unpowered or idle for a long time, Panda's camera bus (logical bus 2)
receives nothing for about 150 s: error passive, REC 127, ~20k stuff/form errors/s,
`interruptRateCan3`, while bus 0 on the same wire (relay open) stays clean.
Route 00000619 showed that closing the relay in that state (car safety mode at
11.8 s) removes LKAS11/FCA11/SCC11/SCC12 from the car bus and latches the stock
SCC/FCA warning until the next ignition cycle, even after bus 2 recovers by itself.
Panda reinitialization (b95733cc) does not change this. The root cause is still
open; the evidence points at the Panda-side bus 2 path (harness box camera pins,
OBD-C cable pair, 3X receptacle or transceiver 3), not the car or camera.

## Behaviour

`selfdrive/pandad/bus2_gate.h` + `PandaSafety::setSafetyMode()`:

- Applies when `CarParams.safetyConfigs[0]` is `hyundai` or `hyundaiLegacy` and the
  internal Panda reports a connected harness (unknown harness also waits).
  CAN-FD Hyundai and other brands are unchanged.
- Before any Panda receives the car safety mode, the logical bus 2 of the internal
  Panda must be healthy for a continuous 2 s window of 10 Hz samples: never error
  passive or bus off, bus 2 and bus 0 receive counters rising every sample, and
  bus 2 errors below 100/s. A sample gap over 0.5 s, Panda uptime going back,
  a counter reset or a harness change restarts the window.
- Until then the Pandas stay in ELM327 param 1: relay open, stock camera path,
  no openpilot actuation. There is no timeout; the wait ends when bus 2 is healthy
  or onroad/ignition ends. The gate only delays the transition; Panda safety
  hooks, forwarding and firmware are unchanged.
- Logical buses are mapped from physical cores by harness orientation
  (`canState0/1/2` are physical; a flipped harness swaps 0 and 2).
- `pandaStates[0].safetyWaitingForBus2` is published while holding. selfdrived adds
  `bus2Waiting` (PERMANENT, priority MID, above the CAN error alerts the same fault
  raises; NO_ENTRY on engage) from the first frame, and ignores only the expected
  safety-model mismatch while waiting. Korean text: "bus2 응답을 기다리는 중입니다." /
  "bus2가 복구되면 openpilot을 사용할 수 있습니다".

What it cannot do: if bus 2 fails after the relay has closed, the camera frames are
already gone; the gate only prevents closing into a known-bad bus 2. Healthy-window
evidence is not a guarantee that bus 2 stays healthy.

## Telemetry (pandad warnings → rlog/qlog logMessage, tmux)

| Line | When |
| --- | --- |
| `bus2_health: onroad start panda_uptime=… harness=… state=…` | onroad + ignition starts |
| `bus2_health: first healthy N s after onroad start` | first healthy window |
| `bus2_health: <old> -> <new> … suppressed=…` | onroad OK↔fault change, at most 1/s; sampling gaps are not logged |
| `bus2_health: offroad after …` | onroad ends |
| `bus2_wait: holding car safety mode … reason=…` / `still waiting` (10 s) / `released after` / `abandoned (offroad) after` / `not required after` | gate state |

Each line carries `b0[...] b2[...]` with EP/BO/REC/TEC/LEC, rx and rates over the window.
`panda_uptime` at onroad start separates the two hypotheses from the handoff: a small
value means the MCU was reset (power loss); a large value with a later bus 2 fault means
the MCU stayed powered and transceiver 3 had only been disabled by power save.

## Debug tools

```bash
python3 -m openpilot.selfdrive.debug.bus2_monitor          # on device, 1 line/s
python3 -m openpilot.selfdrive.debug.bus2_timeline <route|rlog...> [--interval 10]
```

`bus2_timeline` prints status/safety/wait/harness/heartbeat changes, pandad bus2 and
safety log lines, onroad alert changes, and a summary (Panda uptime at log start, first
car safety mode, bus 2 bad periods and relay waits). Per-sample status is a single-interval
view; the gate's decision also needs the 2 s window.

## Validation

Native C++ gate tests (g++/clang++, `-Wshadow -Wformat=2 -Werror`), debug helper
tests, selfdrived alert/translation/wiring tests, pandad build with project flags and
clang `-Wshadow`, synthetic rlog and live-publisher smoke runs of both tools. No Panda,
vehicle installation or road validation.
