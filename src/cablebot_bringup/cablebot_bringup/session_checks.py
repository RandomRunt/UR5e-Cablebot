"""Commands and real-robot pre-flight checks for sessions started from the dashboard.

The same checks as scripts/run_mission.sh real (real-run), without ROS imports so
they can be tested offline. Each check is (name, ok, detail).
"""
import os
import subprocess

import yaml

D435_USB_ID = '8086:0b07'
DEFAULT_REAL_VELOCITY = 0.2  # free-space moves; 0.1 until 2026-11-27


def find_value(tree, key):
    """First value stored under `key` anywhere in a nested YAML mapping, else None."""
    if isinstance(tree, dict):
        if key in tree:
            return tree[key]
        for value in tree.values():
            found = find_value(value, key)
            if found is not None:
                return found
    return None


def load_config(path):
    with open(path) as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError('not a YAML mapping')
    return config


def lsusb_output():
    try:
        return subprocess.run(['lsusb'], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return ''


def ultralytics_importable(python_path):
    env = dict(os.environ, PYTHONPATH=python_path)
    try:
        return subprocess.run(['/usr/bin/python3', '-c', 'import ultralytics'], env=env,
                              capture_output=True, timeout=60).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def real_checks(config_path, lsusb=lsusb_output, exists=os.path.exists, yolo_ok=ultralytics_importable):
    """Everything real-run refuses on. All must pass before a real session starts."""
    if not exists(config_path):
        return [('config', False, f'no config at {config_path}')]
    try:
        config = load_config(config_path)
    except (OSError, ValueError, yaml.YAMLError) as ex:
        return [('config', False, f'{config_path}: {ex}')]
    checks = [('config', True, config_path)]
    for key, why in (('pickup_orientation_calibrated', 'after validating the TCP and grasp orientation'),
                     ('payload_geometry_configured', 'after measuring the plug (payload_dimensions/offset)')):
        ok = find_value(config, key) is True
        checks.append((key, ok, 'true' if ok else f'set {key}: true in the config {why}'))
    if find_value(config, 'launch_d435') is False:
        checks.append(('D435', True, 'not launched (launch_d435: false)'))
    else:
        ok = D435_USB_ID in lsusb()
        checks.append(('D435', ok, 'found' if ok else f'not found (no {D435_USB_ID} in lsusb); replug it'))
    if find_value(config, 'perception_detector') == 'yolo':
        path = os.path.expanduser(str(find_value(config, 'yolo_python_path') or ''))
        if path:
            ok = yolo_ok(path)
            checks.append(('YOLO', ok, 'ultralytics found' if ok else f'ultralytics not installed in {path}'))
    mode = find_value(config, 'gripper_mode')
    if mode == 'serial':
        device = str(find_value(config, 'gripper_serial') or '')
        ok = bool(device) and exists(device)
        checks.append(('Teensy', ok, device if ok else f'gripper Teensy not found at {device or "(unset)"}'))
    else:
        checks.append(('Teensy', True, f'not used (gripper_mode: {mode})'))
    return checks


def velocity(value):
    """Real-run speed: 0 means the default (DEFAULT_REAL_VELOCITY); otherwise must be in (0, 1]."""
    value = float(value)
    if value == 0.0:
        return DEFAULT_REAL_VELOCITY
    if not 0.0 < value <= 1.0:
        raise ValueError('velocity_scale must be in (0, 1]')
    return value


def session_command(root, mode, config_path='', velocity_scale=0.0):
    """The cablebot.sh command a session runs (same as sim-run / real-run use)."""
    cli = os.path.join(root, 'scripts', 'cablebot.sh')
    if mode == 'sim':
        return [cli, 'sim-mission']
    if mode == 'real':
        return [cli, 'pickup', f'bringup_config:={config_path}', 'execute:=true', 'scene_ready:=true',
                f'velocity_scale:={velocity(velocity_scale)}']
    raise ValueError('mode must be sim or real')
