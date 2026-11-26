"""Configure the Linux serial port and assert Teensy's USB connection signal."""
import fcntl
import os
import struct
import termios
import time


def configure_serial_port(fd, baud_rate=115200):
    settings = termios.tcgetattr(fd)
    settings[0] = settings[1] = settings[3] = 0
    # Drop DTR on the last close so Teensy's disconnect/stop check can run.
    settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.HUPCL
    settings[4] = settings[5] = getattr(termios, f'B{baud_rate}')
    termios.tcsetattr(fd, termios.TCSANOW, settings)
    termios.tcflush(fd, termios.TCIOFLUSH)
    # Linux PTYs used in tests have no modem-control lines. Real serial-device
    # errors are propagated, rather than silently leaving Teensy disconnected.
    if not os.ttyname(fd).startswith('/dev/pts/'):
        lines = struct.pack('I', termios.TIOCM_DTR | termios.TIOCM_RTS)
        fcntl.ioctl(fd, termios.TIOCMBIS, lines)
    # Teensy 4.x Serial::operator bool() requires DTR to settle for 15 ms.
    # Allow margin before the first mode-selection request; never arm or home.
    time.sleep(0.05)
