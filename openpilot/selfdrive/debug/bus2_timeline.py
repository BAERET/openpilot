#!/usr/bin/env python3
"""Camera-bus (logical bus 2) timeline from logs: health, relay wait, safety and alerts.

  python3 -m openpilot.selfdrive.debug.bus2_timeline <route or rlog/qlog paths> [--interval 10]

Prints a row whenever the bus 2 status, safety mode, wait flag, harness or
heartbeat state changes (and every --interval seconds), pandad bus2/safety log
lines, onroad alert changes, and a summary of bad bus 2 periods and waits.
Times are seconds from the first message of the log.
"""
import argparse
import json

from openpilot.selfdrive.debug.bus2_health import bus_sample, classify, fmt_bus
from openpilot.tools.lib.logreader import LogReader

BAD = {'bus_off', 'error_passive', 'error_rate', 'no_rx_bus2'}
NON_CAR_SAFETY = {'silent', 'noOutput', 'elm327', 'allOutput'}
LOG_KEYWORDS = ('bus2_', 'setting safety model', 'safety_can_transition', 'heartbeat', 'CAN NACK',
                'Finished FW query', 'CarParams')
MERGE_GAP_S = 2.0


def intervals(points, merge_gap):
  """points: sorted (t, active) samples -> merged [start, end] active intervals."""
  out = []
  for t, active in points:
    if active:
      if out and t - out[-1][1] <= merge_gap:
        out[-1][1] = t
      else:
        out.append([t, t])
  return out


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('route', nargs='+', help='route name, segment range or log paths accepted by LogReader')
  parser.add_argument('--interval', type=float, default=10.0, help='periodic row interval in seconds')
  parser.add_argument('--panda', type=int, default=0, help='panda index (0 = internal panda with the relay)')
  parser.add_argument('--no-logs', action='store_true', help='hide pandad log lines')
  args = parser.parse_args()

  t0 = None
  prev = None  # (t, b0, b2)
  last_key = None
  next_periodic = 0.0
  last_alert = None
  first_uptime = None
  first_car_safety = None
  status_points = []
  wait_points = []

  for path in args.route:
    for msg in LogReader(path):
      if t0 is None:
        t0 = msg.logMonoTime
      t = (msg.logMonoTime - t0) * 1e-9
      which = msg.which()

      if which == 'pandaStates':
        if len(msg.pandaStates) <= args.panda:
          continue
        ps = msg.pandaStates[args.panda]
        b0, b2 = bus_sample(ps, 0), bus_sample(ps, 2)
        dt = t - prev[0] if prev else 0.0
        status = classify(b0, b2, prev[1] if prev else None, prev[2] if prev else None, dt)
        safety = str(ps.safetyModel)
        if first_uptime is None:
          first_uptime = ps.uptime
        if first_car_safety is None and safety not in NON_CAR_SAFETY:
          first_car_safety = (t, safety, ps.safetyParam)
        status_points.append((t, status in BAD))
        wait_points.append((t, ps.safetyWaitingForBus2))

        key = (status, safety, ps.safetyParam, ps.safetyWaitingForBus2, str(ps.harnessStatus), ps.heartbeatLost)
        if key != last_key or t >= next_periodic:
          marker = '*' if last_key is not None and key != last_key else ' '
          fields = [f"{t:8.1f}{marker}{status:<13}", f"safety={safety}/{ps.safetyParam}",
                    f"wait={int(ps.safetyWaitingForBus2)}", f"harness={ps.harnessStatus}", f"hbLost={int(ps.heartbeatLost)}",
                    f"up={ps.uptime}", f"ign={int(ps.ignitionLine)}",
                    fmt_bus('b0', b0, prev[1] if prev else None, dt), fmt_bus('b2', b2, prev[2] if prev else None, dt),
                    f"faults={','.join(str(f) for f in ps.faults) or '-'}"]
          print(' '.join(fields))
          last_key = key
          next_periodic = t + args.interval
        prev = (t, b0, b2)

      elif which == 'logMessage' and not args.no_logs:
        try:
          log = json.loads(msg.logMessage)
        except json.JSONDecodeError:
          continue
        text = log.get('msg')
        text = json.dumps(text) if isinstance(text, dict) else str(text)
        if log.get('ctx', {}).get('daemon') == 'pandad' and any(k in text for k in LOG_KEYWORDS):
          print(f"{t:8.1f}  log  {text[:400]}")

      elif which == 'selfdriveState':
        alert = (msg.selfdriveState.alertText1, msg.selfdriveState.alertText2)
        if alert != last_alert:
          if any(alert):
            print(f"{t:8.1f}  alert {alert[0]!r} / {alert[1]!r}")
          last_alert = alert

  print('\n=== summary ===')
  if first_uptime is None:
    print('no pandaStates found')
    return
  print(f"panda uptime at log start: {first_uptime}s ({'MCU recently reset' if first_uptime < 60 else 'MCU NOT reset at this boot'})")
  if first_car_safety:
    print(f"car safety mode first applied at {first_car_safety[0]:.1f}s: {first_car_safety[1]}/{first_car_safety[2]}")
  else:
    print('car safety mode never applied')
  for name, points in (('bus2 bad', status_points), ('relay wait', wait_points)):
    found = intervals(points, MERGE_GAP_S)
    if not found:
      print(f"{name}: none")
    for start, end in found:
      print(f"{name}: {start:.1f}s -> {end:.1f}s ({end - start:.1f}s)")


if __name__ == '__main__':
  main()
