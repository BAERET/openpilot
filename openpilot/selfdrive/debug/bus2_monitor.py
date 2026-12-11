#!/usr/bin/env python3
"""Live camera-bus (logical bus 2) health on the device, one line per interval.

  python3 -m openpilot.selfdrive.debug.bus2_monitor [--interval 1.0] [--panda 0]

Buses are logical (harness orientation applied). Status is a per-interval view;
pandad's relay gate additionally requires 2 s of continuous healthy samples.
"""
import argparse
import time

import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.debug.bus2_health import bus_sample, classify, fmt_bus


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('--interval', type=float, default=1.0, help='seconds between lines')
  parser.add_argument('--panda', type=int, default=0, help='panda index (0 = internal panda with the relay)')
  args = parser.parse_args()

  sm = messaging.SubMaster(['pandaStates', 'selfdriveState'])
  prev = None  # (mono_time, b0, b2)
  start = time.monotonic()
  last_status = None

  while True:
    sm.update(1000)
    if not sm.updated['pandaStates'] or len(sm['pandaStates']) <= args.panda:
      continue
    now = sm.logMonoTime['pandaStates'] * 1e-9
    if prev is not None and now - prev[0] < args.interval:
      continue

    ps = sm['pandaStates'][args.panda]
    b0, b2 = bus_sample(ps, 0), bus_sample(ps, 2)
    dt = now - prev[0] if prev else 0.0
    status = classify(b0, b2, prev[1] if prev else None, prev[2] if prev else None, dt)
    marker = '*' if last_status is not None and status != last_status else ' '
    faults = ','.join(str(f) for f in ps.faults) or '-'
    alert = sm['selfdriveState'].alertText1 if sm.alive['selfdriveState'] else ''

    fields = [f"{time.monotonic() - start:7.1f}s{marker}{status:<13}", f"safety={ps.safetyModel}/{ps.safetyParam}",
              f"wait={int(ps.safetyWaitingForBus2)}", f"harness={ps.harnessStatus}", f"up={ps.uptime}",
              fmt_bus('b0', b0, prev[1] if prev else None, dt), fmt_bus('b2', b2, prev[2] if prev else None, dt),
              f"faults={faults}", f"alert={alert!r}"]
    print(' '.join(fields), flush=True)
    prev = (now, b0, b2)
    last_status = status


if __name__ == '__main__':
  main()
