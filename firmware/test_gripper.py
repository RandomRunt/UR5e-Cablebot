#!/usr/bin/env python3
"""Direct USB bench test: sensor, servo or both. No ROS, no implicit movement."""
import argparse
import csv
import math
import os
from pathlib import Path
import sys
import termios
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/cablebot_gripper'))
from cablebot_gripper.serial_transport import SerialTransport


def positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError('must be finite and positive')
    return result


def run(args):
    motion = args.mode != 'sensor'
    if motion and (not args.rearm or args.command is None):
        raise ValueError('servo/both require --rearm and --command after inspecting the mechanism')
    if not motion and (args.rearm or args.command or args.angle_deg is not None or args.require_contact):
        raise ValueError('sensor mode is passive; omit motion/contact options')
    if args.command in ('OPEN', 'CLOSE'):
        if args.angle_deg is None or not math.isfinite(args.angle_deg) or not 0 <= args.angle_deg <= 180:
            raise ValueError('OPEN/CLOSE require --angle-deg within current firmware bounds 0..180')
    elif args.angle_deg is not None:
        raise ValueError('HOME uses firmware angle; omit --angle-deg')
    if args.require_contact and (args.mode != 'both' or args.command != 'CLOSE'):
        raise ValueError('--require-contact requires both mode and CLOSE')
    latest = []
    lock = threading.Lock()
    started = time.monotonic()
    stream = None
    fd = None
    transport = None
    writer = None
    try:
        if args.csv:
            stream = open(args.csv, 'x', newline='')
            writer = csv.writer(stream)
            writer.writerow(('elapsed_s', 'raw_adc', 'voltage_v', 'valid', 'fault', 'pwm_active',
                             'contact_checked', 'force_contact_detected'))
        def telemetry(data):
            with lock:
                latest[:] = [(time.monotonic(), data)]
            print('ADC={} V={} valid={} fault={} PWM={} contact={}'.format(
                data.get('force_raw_adc'), data.get('force_voltage_v'), data.get('valid'),
                data.get('fault'), data.get('actuator_enabled'), data.get('force_contact_detected')), flush=True)
            if writer:
                writer.writerow((round(time.monotonic()-started, 3), data.get('force_raw_adc'),
                                 data.get('force_voltage_v'), data.get('valid'), data.get('fault'),
                                 data.get('actuator_enabled'), data.get('contact_checked'),
                                 data.get('force_contact_detected')))
        enabled = args.mode != 'servo'
        def check(allow_fault=False):
            with lock:
                snapshot = latest[0] if latest else None
            if snapshot is None or time.monotonic()-snapshot[0] > 0.5:
                raise RuntimeError('Telemetry missing/stale')
            data = snapshot[1]
            if data.get('sensor_mode_selected') is not True or data.get('fsr_enabled') is not enabled:
                raise RuntimeError('FSR mode mismatch')
            if data.get('fault') is not False and not allow_fault:
                raise RuntimeError('MCU fault: ' + str(data.get('detail')))
            if enabled and (data.get('valid') is not True or type(data.get('force_raw_adc')) is not int
                            or not 0 <= data['force_raw_adc'] < 4095):
                raise RuntimeError('FSR invalid/saturated')
        fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        settings = termios.tcgetattr(fd)
        settings[0] = settings[1] = settings[3] = 0
        settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        settings[4] = settings[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        termios.tcflush(fd, termios.TCIOFLUSH)
        transport = SerialTransport(fd, telemetry)
        transport.select_sensor_mode(enabled, args.timeout)
        # Selection detaches PWM and disarms; await a sample from the new mode.
        selected = time.monotonic()
        while time.monotonic()-selected < args.timeout:
            with lock:
                fresh = bool(latest and latest[0][0] > selected)
            if fresh:
                break
            time.sleep(0.01)
        check(allow_fault=True)
        if motion:
            reply = transport.request(dict(cmd='REARM'), args.timeout)
            if reply.get('ok') is not True or reply.get('completed') is not True:
                raise RuntimeError('REARM rejected: ' + str(reply))
            # Require a post-REARM fault-free sample before commanding motion.
            rearmed = time.monotonic()
            while time.monotonic()-rearmed < args.timeout:
                with lock:
                    fresh = bool(latest and latest[0][0] > rearmed)
                if fresh:
                    break
                time.sleep(0.01)
            check()
            payload = dict(cmd=args.command)
            if args.angle_deg is not None:
                payload['angle_deg'] = args.angle_deg
            if args.require_contact:
                payload['require_contact'] = True
            def canceled():
                check()
                return False
            reply = transport.request(payload, args.timeout, canceled=canceled)
            print('Command:', reply, flush=True)
            if reply.get('ok') is not True or reply.get('completed') is not True:
                raise RuntimeError('Command failed: ' + str(reply))
            if args.require_contact and not (reply.get('contact_checked') is True
                                            and reply.get('force_contact_detected') is True):
                raise RuntimeError('Required FSR contact not confirmed')
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            check(allow_fault=not motion)
            time.sleep(0.02)
        return 0
    finally:
        try:
            if transport:
                try:
                    transport.stop()  # Success, interruption, sensor failure and timeout.
                finally:
                    transport.close()
        finally:
            if fd is not None:
                os.close(fd)
            if stream:
                stream.close()



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('sensor', 'servo', 'both'))
    parser.add_argument('--device', default='/dev/ttyACM0')
    parser.add_argument('--seconds', type=positive, default=5.0)
    parser.add_argument('--timeout', type=positive, default=3.0)
    parser.add_argument('--command', choices=('OPEN', 'CLOSE', 'HOME'))
    parser.add_argument('--angle-deg', type=float)
    parser.add_argument('--rearm', action='store_true')
    parser.add_argument('--require-contact', action='store_true')
    parser.add_argument('--csv', help='new CSV file; existing files are rejected')
    args = parser.parse_args()
    try:
        return run(args)
    except (Exception, KeyboardInterrupt) as ex:
        print(str(ex) or 'Interrupted; STOP requested', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
