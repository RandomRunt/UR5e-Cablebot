"""Exercise serial framing and unsolicited telemetry without ROS or hardware."""
import json
import os
from pathlib import Path
import sys
import threading
import time
import tty
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/cablebot_gripper'))
from cablebot_gripper.gripper_geometry import CLOSE_WIDTHS_M, CLOSED_WIDTH_M, OPEN_WIDTH_M, width_to_angle_deg
from cablebot_gripper.serial_transport import SerialTransport


class TransportTest(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.slave, False)
        self.telemetry = []
        self.transport = SerialTransport(self.slave, self.telemetry.append)

    def tearDown(self):
        self.transport.close()
        os.close(self.master)
        os.close(self.slave)

    def wait_for(self, predicate):
        end = time.monotonic() + 1
        while not predicate() and time.monotonic() < end:
            time.sleep(0.005)
        self.assertTrue(predicate())

    def test_idle_telemetry_split_frames_and_interleaved_reply(self):
        os.write(self.master, b'not json\n[]\n{"event":"tele')
        os.write(self.master, b'metry","current_a":0.2}\n')
        self.wait_for(lambda: len(self.telemetry) == 1)
        def device():
            command = json.loads(os.read(self.master, 4096))
            # ACK for another ID and same-ID telemetry must not finish the command.
            packets = [dict(id=command['id']+1, ok=True),
                       dict(event='telemetry', id=command['id'], current_a=0.3),
                       dict(id=command['id'], ok=True, completed=True)]
            os.write(self.master, ''.join(json.dumps(p)+'\n' for p in packets).encode())
        worker = threading.Thread(target=device); worker.start()
        reply = self.transport.request(dict(cmd='OPEN'), 1)
        worker.join()
        self.assertTrue(reply['completed'])
        self.assertEqual(len(self.telemetry), 2)

    def test_sensor_selection_and_legacy_rejection(self):
        for enabled in (True, False):
            for response_mode in ('matching', 'legacy', 'opposite', 'failure'):
                def device():
                    command = json.loads(os.read(self.master, 4096))
                    self.assertEqual(command['cmd'], 'SET_SENSOR_MODE')
                    self.assertIs(command['use_ina219'], enabled)
                    reply = dict(id=command['id'], ok=response_mode!='failure', completed=True)
                    if response_mode != 'legacy':
                        reply.update(sensor_mode_selected=True,
                                     ina219_enabled=not enabled if response_mode=='opposite' else enabled)
                    os.write(self.master, (json.dumps(reply)+'\n').encode())
                worker = threading.Thread(target=device); worker.start()
                if response_mode != 'matching':
                    with self.assertRaisesRegex(RuntimeError, 'Sensor-mode selection failed'):
                        self.transport.select_sensor_mode(enabled, 1)
                else:
                    reply = self.transport.select_sensor_mode(enabled, 1)
                    self.assertIs(reply['ina219_enabled'], enabled)
                worker.join()

    def test_timeout_cancel_and_stop_id(self):
        with self.assertRaisesRegex(RuntimeError, 'timeout'):
            self.transport.request(dict(cmd='HOME'), 0.03)
        os.read(self.master, 4096)
        with self.assertRaises(InterruptedError):
            self.transport.request(dict(cmd='CLOSE'), 1, canceled=lambda: True)
        os.read(self.master, 4096)
        self.transport.stop()
        self.assertEqual(json.loads(os.read(self.master, 4096)), dict(cmd='STOP', id=0))

    def test_overflow_is_reported_to_transaction(self):
        os.write(self.master, b'x'*9000)
        self.wait_for(lambda: self.transport.error is not None)
        with self.assertRaisesRegex(RuntimeError, 'overflow'):
            self.transport.request(dict(cmd='OPEN'), 0.1)


class GeometryTest(unittest.TestCase):
    def test_hardcoded_widths_stay_in_bench_range(self):
        self.assertAlmostEqual(width_to_angle_deg(CLOSED_WIDTH_M), 150.0)
        self.assertAlmostEqual(width_to_angle_deg(OPEN_WIDTH_M), 58.33, places=2)
        self.assertGreaterEqual(width_to_angle_deg(OPEN_WIDTH_M), 35.0)

    def test_connector_close_widths(self):
        self.assertAlmostEqual(width_to_angle_deg(CLOSE_WIDTHS_M['usb_a']), 108.46, places=2)
        self.assertAlmostEqual(width_to_angle_deg(CLOSE_WIDTHS_M['rj45']), 121.35, places=2)
        self.assertLess(CLOSE_WIDTHS_M['usb_a'], 0.016)
        self.assertLess(CLOSE_WIDTHS_M['rj45'], 0.0115)

    def test_half_open_park_angle(self):
        self.assertAlmostEqual(width_to_angle_deg(0.0209), 90.13, places=2)


if __name__ == '__main__':
    unittest.main()
