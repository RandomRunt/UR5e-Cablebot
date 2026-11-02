#!/usr/bin/env python3
"""Record labelled Teensy INA219 trials and summarise observed current (no ROS)."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import statistics
import sys
import termios
import threading
import time

# Reuse the production newline/ID/telemetry transport without importing ROS.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/cablebot_gripper'))
from cablebot_gripper.serial_transport import SerialTransport

LABELS = ('idle', 'open', 'free_close', 'cable_grip')
FIELDS = ('elapsed_s', 'sensor_mode_selected', 'ina219_enabled', 'mcu_time_ms', 'valid', 'shunt_verified', 'fault',
          'actuator_enabled', 'current_a', 'bus_voltage_v', 'shunt_voltage_mv',
          'power_w', 'commanded_pulse_us', 'contact_checked',
          'current_contact_detected', 'contact_command_id', 'detail')


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('must be finite and positive')
    return number


def usable(row):
    return (row.get('valid') is True and row.get('shunt_verified') is True
            and row.get('fault') is False
            and all(type(row.get(k)) in (int, float) and math.isfinite(row[k])
                    for k in ('current_a', 'bus_voltage_v')))


def statistics_for(rows):
    good = [r for r in rows if usable(r)]
    currents = sorted(abs(r['current_a']) for r in good)
    if not currents:
        return {'samples': len(rows), 'usable_samples': 0}
    return dict(samples=len(rows), usable_samples=len(good),
                mean_abs_current_a=statistics.mean(currents),
                p95_abs_current_a=currents[math.ceil(0.95 * len(currents)) - 1],
                peak_abs_current_a=currents[-1],
                min_bus_voltage_v=min(r['bus_voltage_v'] for r in good),
                active_samples=sum(r.get('actuator_enabled') is True for r in good))


def record(args):
    if args.rearm and not args.command:
        raise ValueError('--rearm is only allowed with an explicit motion command')
    if args.command in ('OPEN', 'CLOSE') and args.angle_deg is None:
        raise ValueError('OPEN/CLOSE require --angle-deg')
    if args.angle_deg is not None and (args.command not in ('OPEN', 'CLOSE')
                                     or not math.isfinite(args.angle_deg) or args.angle_deg < 0):
        raise ValueError('--angle-deg requires OPEN/CLOSE and finite nonnegative degrees')
    expected = {'idle': None, 'open': 'OPEN', 'free_close': 'CLOSE', 'cable_grip': 'CLOSE'}
    if expected[args.label] != args.command:
        raise ValueError('label/command mismatch; idle is passive, open uses OPEN, closing uses CLOSE')
    if args.seconds < args.timeout and args.command:
        raise ValueError('--seconds must be at least --timeout for commanded trials')
    # Reserve a new directory before opening hardware; never overwrite a trial.
    args.output.mkdir(parents=True, exist_ok=False)
    rows, latest = [], []
    lock = threading.Lock()
    started = None
    failure = None
    result = None
    fd = None
    transport = None

    def telemetry(data):
        with lock:
            latest[:] = [(time.monotonic(), dict(data))]
            if started is not None:
                rows.append(dict(data, elapsed_s=time.monotonic() - started))

    def check(allow_fault=False):
        with lock:
            snapshot = latest[0] if latest else None
        if snapshot is None or time.monotonic() - snapshot[0] > args.stale_seconds:
            raise RuntimeError('Telemetry missing/stale')
        reading = dict(snapshot[1])
        if allow_fault and reading.get('fault') is True:
            reading['fault'] = False
        if not usable(reading):
            raise RuntimeError('Require valid, shunt-verified, fault-free INA219 telemetry')
        return snapshot

    try:
        fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        settings = termios.tcgetattr(fd)
        settings[0] = settings[1] = settings[3] = 0
        settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        settings[4] = settings[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        transport = SerialTransport(fd, telemetry)
        transport.select_sensor_mode(True, args.timeout)
        selected_at = time.monotonic()
        deadline = time.monotonic() + args.timeout
        while (not latest or latest[0][0] <= selected_at) and time.monotonic() < deadline:
            time.sleep(0.02)
        check(allow_fault=args.rearm)
        if latest[0][1].get('sensor_mode_selected') is not True or latest[0][1].get('ina219_enabled') is not True:
            raise RuntimeError('MCU did not provide INA219-enabled telemetry')
        if args.command:
            if args.rearm:
                result = transport.request(dict(cmd='REARM'), args.timeout)
                if result.get('ok') is not True or result.get('completed') is not True:
                    raise RuntimeError('Explicit REARM rejected: ' + str(result))
                # Wait for fresh post-REARM telemetry, not the prior latched-fault sample.
                rearmed_at = time.monotonic()
                deadline = rearmed_at + args.stale_seconds
                while time.monotonic() < deadline:
                    with lock:
                        fresh = latest and latest[0][0] > rearmed_at
                    if fresh:
                        break
                    time.sleep(0.01)
                check()
            started = time.monotonic()
            payload = dict(cmd=args.command, angle_deg=args.angle_deg)
            # No implicit REARM, homing, pulse sweep or limit changes.
            def canceled():
                try:
                    check()
                    return False
                except RuntimeError:
                    return True
            result = transport.request(payload, args.timeout, canceled=canceled)
            if result.get('ok') is not True or result.get('completed') is not True:
                raise RuntimeError('MCU command did not complete: ' + str(result))
        if started is None:
            started = time.monotonic()
        while time.monotonic() - started < args.seconds:
            check()
            time.sleep(0.02)
        check()
        if not rows or any(not usable(r) for r in rows):
            raise RuntimeError('Trial includes missing/invalid/faulted electrical readings')
        if args.label == 'idle' and any(r.get('actuator_enabled') is True for r in rows):
            raise RuntimeError('Idle trial includes PWM activity; disable startup homing and wait for motion to finish')
        if args.command and not any(r.get('actuator_enabled') is True for r in rows):
            raise RuntimeError('No active-command telemetry captured; increase telemetry rate/window')
    except (Exception, KeyboardInterrupt) as ex:
        failure = str(ex) or type(ex).__name__
    finally:
        if transport:
            if args.command:
                try:
                    transport.stop()  # Also on success; latch STOP after bench actuation.
                except Exception as ex:
                    failure = failure or 'STOP send failed: ' + str(ex)
            transport.close()
        if fd is not None:
            os.close(fd)
        summary = dict(schema=1, label=args.label, command=args.command,
                       angle_deg=args.angle_deg, rearm_requested=args.rearm,
                       requested_seconds=args.seconds,
                       status='failed' if failure else 'recorded', error=failure,
                       command_reply=result, statistics=statistics_for(rows),
                       notes=args.notes, device=args.device,
                       limitation='Sampled current is not proof of grip; fast peaks may be missed.')
        with (args.output / 'samples.csv').open('x', newline='') as stream:
            writer = csv.DictWriter(stream, FIELDS, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(rows)
        (args.output / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    print(json.dumps(summary, indent=2))
    return 1 if failure else 0


def report(args):
    groups = {label: [] for label in LABELS}
    excluded = []
    seen = set()
    for path in args.trials:
        path = (path / 'summary.json' if path.is_dir() else path).resolve()
        if path in seen:
            continue
        seen.add(path)
        data = json.loads(path.read_text())
        stats = data.get('statistics', {})
        peak = stats.get('peak_abs_current_a')
        if (data.get('status') != 'recorded' or data.get('label') not in groups
                or stats.get('usable_samples', 0) < args.min_samples
                or (data.get('label') != 'idle' and stats.get('active_samples', 0) < 1)
                or type(peak) not in (int, float) or not math.isfinite(peak)):
            excluded.append(str(path))
            continue
        groups[data['label']].append(stats)
    output = dict(groups={k: dict(trials=len(v),
                  peak_abs_current_a=max((s['peak_abs_current_a'] for s in v), default=None),
                  min_bus_voltage_v=min((s['min_bus_voltage_v'] for s in v), default=None))
                  for k, v in groups.items()}, excluded=excluded)
    complete = all(len(v) >= args.min_trials for v in groups.values())
    output['candidate_max_current_a'] = None
    output['reason'] = 'Need repeated valid trials in every label and explicit --margin-a / --ceiling-a'
    if complete and args.margin_a is not None and args.ceiling_a is not None:
        peak = max(s['peak_abs_current_a'] for values in groups.values() for s in values)
        candidate = peak + args.margin_a
        if candidate < args.ceiling_a:
            output['candidate_max_current_a'] = round(candidate, 6)
            output['reason'] = 'Observed peak plus supplied margin; bench validation required, not applied to firmware'
        else:
            output['reason'] = 'Peak plus margin reaches/exceeds supplied hardware ceiling; no candidate'
    output['limitation'] = ('No grip/contact threshold inferred. Current overlaps jams/end stops; '
                            '100 ms telemetry can miss peaks seen by 50 ms firmware checks. '
                            'Ceiling must reflect the weakest component, not just INA219 full scale.')
    print(json.dumps(output, indent=2, allow_nan=False))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    capture = sub.add_parser('record', help='record one labelled trial; no movement unless --command given')
    capture.add_argument('--device', required=True)
    capture.add_argument('--label', choices=LABELS, required=True)
    capture.add_argument('--output', type=Path, required=True)
    capture.add_argument('--seconds', type=positive, default=5.0)
    capture.add_argument('--timeout', type=positive, default=3.0)
    capture.add_argument('--stale-seconds', type=positive, default=0.5)
    capture.add_argument('--command', choices=('OPEN', 'CLOSE'))
    capture.add_argument('--angle-deg', type=float)
    capture.add_argument('--notes', default='')
    capture.add_argument('--rearm', action='store_true',
                         help='explicitly request REARM before this motion trial after bench inspection')
    capture.set_defaults(run=record)
    summary = sub.add_parser('report', help='summarise repeated trials; optionally calculate a review candidate')
    summary.add_argument('trials', nargs='+', type=Path)
    summary.add_argument('--margin-a', type=positive)
    summary.add_argument('--ceiling-a', type=positive)
    summary.add_argument('--min-trials', type=int, default=3)
    summary.add_argument('--min-samples', type=int, default=10)
    summary.set_defaults(run=report)
    args = parser.parse_args()
    if args.mode == 'report' and (args.min_trials < 1 or args.min_samples < 1):
        parser.error('minimum trial/sample counts must be positive')
    try:
        return args.run(args)
    except (ValueError, OSError) as ex:
        parser.exit(1, str(ex) + '\n')


if __name__ == '__main__':
    sys.exit(main())
