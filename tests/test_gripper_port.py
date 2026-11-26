"""Check raw serial setup and DTR requests without accessing USB hardware."""
import errno
import os
from pathlib import Path
import struct
import sys
import termios
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_gripper'))
from cablebot_gripper.serial_port import configure_serial_port


class PortTest(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = os.openpty()

    def tearDown(self):
        os.close(self.master); os.close(self.slave)

    def test_pty_setup_without_modem_lines(self):
        with patch('cablebot_gripper.serial_port.fcntl.ioctl') as ioctl:
            configure_serial_port(self.slave)
            ioctl.assert_not_called()
        settings = termios.tcgetattr(self.slave)
        self.assertEqual(settings[3], 0)
        self.assertTrue(settings[2] & termios.HUPCL)
        self.assertEqual(settings[4:6], [termios.B115200, termios.B115200])

    def test_real_device_asserts_dtr_rts_and_settles(self):
        with patch('cablebot_gripper.serial_port.os.ttyname', return_value='/dev/ttyACM0'), \
             patch('cablebot_gripper.serial_port.fcntl.ioctl') as ioctl, \
             patch('cablebot_gripper.serial_port.time.sleep') as sleep:
            configure_serial_port(self.slave)
            fd, operation, mask = ioctl.call_args.args
            self.assertEqual(fd, self.slave)
            self.assertEqual(operation, termios.TIOCMBIS)
            self.assertEqual(struct.unpack('I', mask)[0], termios.TIOCM_DTR | termios.TIOCM_RTS)
            sleep.assert_called_once_with(0.05)

    def test_real_modem_control_failure_is_not_silenced(self):
        with patch('cablebot_gripper.serial_port.os.ttyname', return_value='/dev/ttyACM0'), \
             patch('cablebot_gripper.serial_port.fcntl.ioctl', side_effect=OSError(errno.ENOTTY, 'unsupported')):
            with self.assertRaises(OSError):
                configure_serial_port(self.slave)


if __name__ == '__main__':
    unittest.main()
