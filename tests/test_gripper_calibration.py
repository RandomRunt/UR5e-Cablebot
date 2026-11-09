"""FSR bench tool PTY checks; synthetic telemetry, no servo or FSR hardware."""
import json
import os
from pathlib import Path
import select
import subprocess
import threading
import time
import tty
import unittest

ROOT = Path(__file__).resolve().parents[1]


class BenchTest(unittest.TestCase):
    def exercise(self, mode, failure=None, strict=False):
        master, slave = os.openpty()
        tty.setraw(slave)
        commands = []
        done = threading.Event()
        enabled = mode != 'servo'
        state = dict(selected=False, fault=False, valid=True)
        def device():
            buf = b''
            while not done.is_set():
                if state['selected'] and failure != 'stale':
                    packet = dict(event='telemetry', sensor_mode_selected=True, fsr_enabled=enabled,
                                  valid=enabled and state['valid'], fault=state['fault'],
                                  force_raw_adc=700, force_voltage_v=0.56 if enabled else None,
                                  actuator_enabled=False, contact_checked=False, force_contact_detected=False)
                    os.write(master, (json.dumps(packet)+'\n').encode())
                if not select.select([master], [], [], 0.02)[0]:
                    continue
                buf += os.read(master, 4096)
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    command = json.loads(line)
                    commands.append(command)
                    cmd = command['cmd']
                    reply = dict(id=command['id'], ok=True, completed=True)
                    if cmd == 'SET_SENSOR_MODE':
                        state['selected'] = True
                        reply.update(sensor_mode_selected=True, fsr_enabled=command['use_fsr'])
                    if cmd == 'CLOSE':
                        reply.update(contact_checked=True, force_contact_detected=failure != 'contact')
                        if failure == 'invalid':
                            state['valid'] = False
                            continue
                        if failure == 'timeout':
                            continue
                    os.write(master, (json.dumps(reply)+'\n').encode())
        worker = threading.Thread(target=device)
        worker.start()
        args = ['/usr/bin/python3', str(ROOT/'firmware/test_gripper.py'), mode,
                '--device', os.ttyname(slave), '--seconds', '0.15', '--timeout', '0.7']
        if mode != 'sensor':
            args += ['--rearm', '--command', 'CLOSE', '--angle-deg', '80']
        if strict:
            args += ['--require-contact']
        try:
            result = subprocess.run(args, capture_output=True, text=True, timeout=6)
            end = time.monotonic()+0.5
            while not any(c['cmd']=='STOP' for c in commands) and time.monotonic()<end:
                time.sleep(0.01)
            self.assertEqual(result.returncode, 1 if failure else 0, result.stderr)
            self.assertTrue(any(c['cmd']=='STOP' for c in commands), result.stderr)
            self.assertIs(commands[0]['use_fsr'], enabled)
            motions = [c for c in commands if c['cmd'] in ('REARM', 'CLOSE', 'OPEN', 'HOME')]
            self.assertEqual(len(motions), 0 if mode == 'sensor' or failure == 'stale' else 2)
        finally:
            done.set(); worker.join(); os.close(master); os.close(slave)

    def test_separate_and_combined(self):
        for mode in ('sensor', 'servo', 'both'):
            with self.subTest(mode=mode):
                self.exercise(mode, strict=mode == 'both')

    def test_failures_stop(self):
        for failure in ('stale', 'invalid', 'timeout', 'contact'):
            with self.subTest(failure=failure):
                self.exercise('both', failure, strict=True)

    def test_motion_requires_explicit_options(self):
        for args in (['sensor', '--rearm'], ['servo'], ['both', '--rearm', '--command', 'CLOSE'],
                     ['both', '--rearm', '--command', 'CLOSE', '--angle-deg', 'nan']):
            result = subprocess.run(['/usr/bin/python3', str(ROOT/'firmware/test_gripper.py'), *args],
                                    capture_output=True, text=True, timeout=2)
            self.assertNotEqual(result.returncode, 0)
            self.assertNotIn('No such file', result.stderr) # Validation occurs before opening hardware.


if __name__ == '__main__':
    unittest.main()
