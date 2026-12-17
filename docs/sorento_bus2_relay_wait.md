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

## Late recovery

The original wait could finish long after the startup checks at ControlsReady
counts 104 and 105. SCC12 was already registered through the AEB read path,
while SCC11 and LKAS11 could remain absent for the entire session. In the
Hyundai forwarding hook, an accepted SCC12 transmission suppresses forwarding
of SCC11, SCC12 and SCC14 for 400 ms. Repeated SCC12 alone could therefore
leave the car without SCC11. This is a plausible cause of the persistent
warning. The logs alone cannot establish the ECU's response to a different
sequence of transmissions.

## Behaviour

`selfdrive/pandad/bus2_gate.h` + `PandaSafety::setSafetyMode()`:

- Applies to `hyundai` or `hyundaiLegacy` in `CarParams.safetyConfigs[0]` with
  both LONG and CAMERA_SCC set. Missing or unknown harness status holds the
  gate. CAN-FD, radar SCC, stock longitudinal control and other brands skip it.
- Before any Panda receives the car safety mode, the logical bus 2 of the internal
  Panda must be healthy for a continuous 2 s window of 10 Hz samples: never error
  passive or bus off, bus 2 and bus 0 receive counters rising every sample, and
  no increase in bus 2 errors. The final bus 2 REC must be zero. A missing
  health read, a gap over 0.5 s, Panda uptime going back, a counter reset or
  a harness change restarts the window.
- card keeps parsing during the wait. It retries discovery of LKAS11, SCC11
  and SCC12 on logical bus 2 even after startup. SCC13 and SCC14 are optional.
  An address sighting or a zero-initialized dictionary cannot authorize release.
  pandad requires an updated, valid carState whose `cameraSccTemplateMonoTime`
  (oldest of the three full decoded frames, boot clock in ns) is at most 150 ms
  old. A healthy bus can therefore still be waiting with `reason=no_templates`.
- Until then the Pandas stay in ELM327 param 1: relay open, stock camera path,
  no openpilot actuation. The wait has no timeout. It ends on release or when
  onroad/ignition ends. Panda safety hooks, forwarding and firmware are unchanged.
- card skips controller application while the wait flag is set. After release
  the controller generates SCC11 and SCC12 as a pair and suppresses active
  steering while ACC reports a fault, including requests from AlwaysLateral.
  LKAS11 can carry an inactive steering request. Fault indications remain visible.
- Logical buses are mapped from physical cores by harness orientation
  (`canState0/1/2` are physical; a flipped harness swaps 0 and 2).
- `pandaStates[0].safetyWaitingForBus2` is published while holding. selfdrived adds
  `bus2Waiting` (PERMANENT, priority MID, above the CAN error alerts the same fault
  raises, NO_ENTRY and IMMEDIATE_DISABLE) from the first frame, and ignores only
  the waiting Panda's expected ELM327 param 1 mismatch. Korean text "bus2 응답을 기다리는 중입니다." /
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

The recovery change was checked with native C++ gate tests, focused Python tests
and offline replay of three recorded starts. With delayed camera recovery, the
original 40 s comparison interval contained 2,000 host SCC12 messages, zero
SCC11 and zero LKAS11. The updated controller produced 2,000 of each SCC message
and 4,000 LKAS11 in the same interval. The two restart cases retained these rates.

The input traces include the original relay switch and recorded ACC faults.
Replaying them verifies host message generation and the gate decision on those
inputs. The updated pandad still needs a device build and hardware validation of
relay timing, accepted CAN traffic and the vehicle warning.
