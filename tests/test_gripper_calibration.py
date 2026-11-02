"""Calibration CLI exercised with synthetic serial telemetry, never real hardware."""
import importlib.util
import json
import os
from pathlib import Path
import select
import subprocess
import tempfile
import threading
import time
import tty
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'firmware/calibrate_gripper.py'
spec = importlib.util.spec_from_file_location('calibration', SCRIPT)
calibration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibration)


class CalibrationTest(unittest.TestCase):
    def capture(self, folder, command=False, fault=False, stale=False, rearm=False):
        master, slave = os.openpty()
        tty.setraw(slave)
        stopped = threading.Event()
        packets = []

        def device():
            buffer = b''
            active_until = 0
            active_id = None
            latched_fault = rearm
            while not stopped.is_set():
                now = time.monotonic()
                active = now < active_until
                if not (stale and any(p['cmd']=='CLOSE' for p in packets)):
                    msg = dict(event='telemetry', sensor_mode_selected=True, ina219_enabled=True, valid=True, shunt_verified=True,
                               fault=bool(latched_fault or (fault and active)), current_a=0.7 if active else 0.1,
                               bus_voltage_v=4.9, actuator_enabled=active, mcu_time_ms=100,
                               shunt_voltage_mv=10, power_w=0.49, commanded_pulse_us=1500,
                               detail='SYNTHETIC')
                    os.write(master, (json.dumps(msg) + '\n').encode())
                if active_id is not None and not active and not stale:
                    os.write(master, (json.dumps(dict(id=active_id, ok=True, completed=True)) + '\n').encode())
                    active_id = None
                if not select.select([master], [], [], 0.02)[0]:
                    continue
                buffer += os.read(master, 4096)
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    packet = json.loads(line)
                    packets.append(packet)
                    if packet['cmd'] == 'SET_SENSOR_MODE':
                        os.write(master, (json.dumps(dict(id=packet['id'], ok=True, completed=True,
                            sensor_mode_selected=True, ina219_enabled=packet['use_ina219'])) + '\n').encode())
                    if packet['cmd'] == 'REARM':
                        latched_fault = False
                        os.write(master, (json.dumps(dict(id=packet['id'], ok=True, completed=True)) + '\n').encode())
                    if packet['cmd'] == 'CLOSE':
                        active_until = time.monotonic() + 0.15
                        active_id = packet['id']

        worker = threading.Thread(target=device)
        worker.start()
        args = ['/usr/bin/python3', str(SCRIPT), 'record', '--device', os.ttyname(slave),
                '--label', 'cable_grip' if command else 'idle', '--output', str(folder),
                '--seconds', '0.5', '--timeout', '0.3', '--stale-seconds', '0.1']
        if command:
            args += ['--command', 'CLOSE', '--angle-deg', '35']
        if rearm:
            args += ['--rearm']
        try:
            result = subprocess.run(args, capture_output=True, text=True, timeout=5)
        finally:
            stopped.set()
            worker.join(timeout=2)
            os.close(master)
            os.close(slave)
        return result, packets

    def test_passive_and_commanded_trials(self):
        with tempfile.TemporaryDirectory() as folder:
            result, packets = self.capture(Path(folder) / 'idle')
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
            self.assertEqual([p['cmd'] for p in packets], ['SET_SENSOR_MODE'])
            self.assertTrue(packets[0]['use_ina219'])
            result, packets = self.capture(Path(folder) / 'grip', command=True, rearm=True)
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
            self.assertEqual(packets[1]['cmd'], 'REARM')
            self.assertEqual(packets[2]['cmd'], 'CLOSE')
            self.assertEqual(packets[2]['angle_deg'], 35)
            self.assertEqual(packets[-1], dict(cmd='STOP', id=0))
            data = json.loads((Path(folder) / 'grip/summary.json').read_text())
            self.assertEqual(data['statistics']['peak_abs_current_a'], 0.7)
            self.assertGreater(data['statistics']['active_samples'], 0)
            self.assertTrue((Path(folder) / 'grip/samples.csv').is_file())

    def test_fault_and_stale_abort_with_stop_and_saved_evidence(self):
        for option in ('fault', 'stale'):
            with self.subTest(option=option), tempfile.TemporaryDirectory() as folder:
                result, packets = self.capture(Path(folder) / 'failed', command=True, **{option: True})
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertEqual(packets[-1], dict(cmd='STOP', id=0))
                data = json.loads((Path(folder) / 'failed/summary.json').read_text())
                self.assertEqual(data['status'], 'failed')
                self.assertIsNotNone(data['error'])

    def test_report_requires_repeats_margin_and_hardware_headroom(self):
        with tempfile.TemporaryDirectory() as folder:
            paths = []
            for label in calibration.LABELS:
                for index in range(3):
                    path = Path(folder) / f'{label}-{index}.json'
                    path.write_text(json.dumps(dict(status='recorded', label=label,
                        statistics=dict(usable_samples=20, active_samples=10,
                                        peak_abs_current_a=0.7, min_bus_voltage_v=4.9))))
                    paths.append(str(path))
            def report(extra, inputs=paths):
                result = subprocess.run(['/usr/bin/python3', str(SCRIPT), 'report',
                                         *inputs, *extra], capture_output=True, text=True, check=True)
                return json.loads(result.stdout)
            self.assertIsNone(report([])['candidate_max_current_a'])
            args = ['--margin-a', '0.2', '--ceiling-a', '1.0']
            self.assertEqual(report(args)['candidate_max_current_a'], 0.9)
            self.assertIsNone(report(['--margin-a', '0.3', '--ceiling-a', '1.0'])['candidate_max_current_a'])
            self.assertIsNone(report(args, paths[:-1] + [paths[0]])['candidate_max_current_a'])
            self.assertIsNone(report(args, paths[:3])['candidate_max_current_a'])

    def test_invalid_measurements_excluded(self):
        rows = [dict(valid=True, shunt_verified=True, fault=False,
                     current_a=-0.4, bus_voltage_v=4.8),
                dict(valid=True, shunt_verified=False, fault=False,
                     current_a=20, bus_voltage_v=5),
                dict(valid=False, shunt_verified=True, fault=False,
                     current_a=None, bus_voltage_v=None)]
        stats = calibration.statistics_for(rows)
        self.assertEqual(stats['usable_samples'], 1)
        self.assertEqual(stats['peak_abs_current_a'], 0.4)


if __name__ == '__main__':
    unittest.main()
