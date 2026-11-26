"""Resolve a Teensy USB topology selector without depending on tty numbering."""
from pathlib import Path
import re


DEFAULT_SERIAL_DEVICE = 'usb3/3-7'


def resolve_serial_device(selector, sysfs_root=Path('/sys/bus/usb/devices'), dev_root=Path('/dev')):
    """Accept usbBUS/BUS-PORT[.PORT] or an ordinary serial device path.

    Inspect sysfs only; never open a serial port or select another USB device.
    The deployed firmware uses Teensyduino's USB Type Serial (16c0:0483).
    """
    match = re.fullmatch(r'usb([0-9]+)/([0-9]+-[0-9]+(?:\.[0-9]+)*)', selector)
    if match is None:
        if selector.startswith('usb'):
            raise ValueError('USB serial selector must look like usb3/3-7')
        return selector
    bus, port = match.groups()
    if port.split('-', 1)[0] != bus:
        raise ValueError('USB bus and port numbers disagree: ' + selector)
    device = Path(sysfs_root) / port
    try:
        vendor = (device / 'idVendor').read_text().strip().lower()
        product = (device / 'idProduct').read_text().strip().lower()
    except FileNotFoundError as ex:
        raise FileNotFoundError('No USB device at ' + selector + '; connect the Teensy to that port') from ex
    if (vendor, product) != ('16c0', '0483'):
        raise ValueError(f'{selector} is {vendor}:{product}, not Teensy USB Serial (16c0:0483); '
                         'select USB Type Serial when compiling the firmware')
    candidates = sorted({path.name for path in device.glob(port + ':*/tty/ttyACM*')})
    if len(candidates) != 1:
        raise RuntimeError(f'{selector} must expose exactly one serial endpoint; found {candidates}')
    return str(Path(dev_root) / candidates[0])
