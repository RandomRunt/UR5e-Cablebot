"""Synthetic sysfs checks for the Teensy USB selector; never open hardware."""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_gripper'))
from cablebot_gripper.serial_device import resolve_serial_device


class DeviceTest(unittest.TestCase):
    def test_tracks_tty_renumbering_only_at_selected_port(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for port, name in [('3-7', 'ttyACM1'), ('3-8', 'ttyACM0')]:
                device = root / port
                (device / (port + ':1.0') / 'tty' / name).mkdir(parents=True)
                (device / 'idVendor').write_text('16c0\n')
                (device / 'idProduct').write_text('0483\n')
            self.assertEqual(resolve_serial_device('usb3/3-7', root), '/dev/ttyACM1')
            endpoint = root / '3-7/3-7:1.0/tty/ttyACM1'
            endpoint.rename(endpoint.with_name('ttyACM4'))
            self.assertEqual(resolve_serial_device('usb3/3-7', root), '/dev/ttyACM4')

    def test_missing_wrong_and_ambiguous_devices_fail(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with self.assertRaisesRegex(FileNotFoundError, 'No USB device'):
                resolve_serial_device('usb3/3-7', root)
            device = root / '3-7'
            device.mkdir()
            (device / 'idVendor').write_text('1234')
            (device / 'idProduct').write_text('0483')
            with self.assertRaisesRegex(ValueError, 'not Teensy USB Serial'):
                resolve_serial_device('usb3/3-7', root)
            (device / 'idVendor').write_text('16c0')
            with self.assertRaisesRegex(RuntimeError, 'exactly one'):
                resolve_serial_device('usb3/3-7', root)
            for name in ('ttyACM1', 'ttyACM2'):
                (device / '3-7:1.0/tty' / name).mkdir(parents=True)
            with self.assertRaisesRegex(RuntimeError, 'exactly one'):
                resolve_serial_device('usb3/3-7', root)

    def test_explicit_paths_and_invalid_selectors(self):
        for path in ('/dev/pts/4', '/dev/serial/by-id/teensy', '/dev/ttyACM1'):
            self.assertEqual(resolve_serial_device(path), path)
        for selector in ('usb3/4-7', 'usb3/../3-7', 'usb3'):
            with self.assertRaises(ValueError):
                resolve_serial_device(selector)


if __name__ == '__main__':
    unittest.main()
