"""Dashboard session commands and real-robot pre-flight checks; offline, no ROS or hardware."""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_bringup'))
from cablebot_bringup.session_checks import real_checks, session_command, velocity  # noqa: E402

READY = """
bringup:
  ros__parameters:
    gripper_mode: serial
    gripper_serial: /dev/serial/by-id/teensy
    perception_detector: yolo
    yolo_python_path: '~/.local/share/cablebot_yolo'
    pickup_orientation_calibrated: true
motion_controller:
  ros__parameters:
    payload_geometry_configured: true
"""


class SessionChecks(unittest.TestCase):
    def checks(self, text, lsusb='Bus 002 Device 003: ID 8086:0b07 Intel Corp.', devices=(), yolo=True):
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as stream:
            stream.write(text)
        present = {stream.name, *devices}
        result = real_checks(stream.name, lsusb=lambda: lsusb, exists=lambda p: p in present,
                             yolo_ok=lambda path: yolo)
        Path(stream.name).unlink()
        return {name: (ok, detail) for name, ok, detail in result}

    def test_all_ready(self):
        result = self.checks(READY, devices=['/dev/serial/by-id/teensy'])
        self.assertTrue(all(ok for ok, _ in result.values()), result)
        self.assertEqual(set(result), {'config', 'pickup_orientation_calibrated', 'payload_geometry_configured',
                                       'D435', 'YOLO', 'Teensy'})

    def test_each_refusal(self):
        result = self.checks(READY.replace('calibrated: true', 'calibrated: false'), lsusb='', yolo=False)
        for name in ('pickup_orientation_calibrated', 'D435', 'YOLO', 'Teensy'):
            self.assertFalse(result[name][0], name)
        self.assertTrue(result['payload_geometry_configured'][0])

    def test_missing_config_and_unused_devices(self):
        missing = real_checks('/nonexistent/bringup.yaml', exists=lambda p: False)
        self.assertEqual(missing[0][:2], ('config', False))
        text = READY.replace('gripper_mode: serial', 'gripper_mode: mock') + '\n' \
            .join(['', 'extra:', '  launch_d435: false'])
        result = self.checks(text, lsusb='')
        self.assertTrue(result['Teensy'][0])
        self.assertTrue(result['D435'][0])

    def test_commands_match_the_terminal_runs(self):
        self.assertEqual(session_command('/repo', 'sim'), ['/repo/scripts/cablebot.sh', 'sim-mission'])
        real = session_command('/repo', 'real', '/repo/config/local/bringup.yaml', 0.0)
        self.assertEqual(real, ['/repo/scripts/cablebot.sh', 'pickup', 'bringup_config:=/repo/config/local/bringup.yaml',
                                'execute:=true', 'scene_ready:=true', 'velocity_scale:=0.2'])
        self.assertIn('velocity_scale:=0.25', session_command('/repo', 'real', 'c.yaml', 0.25))
        for bad in (-0.1, 1.5):
            with self.assertRaises(ValueError):
                velocity(bad)
        with self.assertRaises(ValueError):
            session_command('/repo', 'demo')


if __name__ == '__main__':
    unittest.main()
