"""Depth-camera reference for the insertion (no ROS).

At the insertion pose the D435 sits at a fixed place relative to the port, and the ports are
at a fixed distance from the box edge, so the depth it reads should be the same every time
the plug is really in a port. Each successful insertion stores what the camera read; later
insertions compare their reading with that history, and the difference along the camera's
viewing direction is the position error.

Everything here is raw geometry on one depth image: nothing is assumed about what the camera
sees. Whether the readings repeat is judged from the stored history (its spread).
"""
import json
import math
import os
import statistics
import time

import numpy as np


def decode(encoding, height, width, step, data, big_endian=False):
    """sensor_msgs/Image depth (16UC1 millimetres or 32FC1 metres) as a float array in metres,
    NaN where there is no reading."""
    if encoding in ('16UC1', 'mono16'):
        kind, scale = np.dtype('>u2' if big_endian else '<u2'), 0.001
    elif encoding == '32FC1':
        kind, scale = np.dtype('>f4' if big_endian else '<f4'), 1.0
    else:
        raise ValueError(f'Unsupported depth encoding: {encoding}')
    rows = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)[:, :width*kind.itemsize]
    depth = rows.copy().view(kind).reshape(height, width).astype(np.float64)*scale
    depth[~np.isfinite(depth) | (depth <= 0.0)] = np.nan
    return depth


def region(depth, top, bottom, left, right):
    """(median in metres or None, fraction of valid pixels) of an image part given as fractions."""
    h, w = depth.shape
    part = depth[int(top*h):max(int(top*h) + 1, int(bottom*h)), int(left*w):max(int(left*w) + 1, int(right*w))]
    valid = part[np.isfinite(part)]
    if valid.size == 0:
        return None, 0.0
    return float(np.median(valid)), float(valid.size)/float(part.size)


def signature(depth):
    """What is kept of one depth image: the centre reading (middle fifth of the image) and a
    3 x 3 grid of medians over the whole image, each with its fraction of valid pixels."""
    centre, valid = region(depth, 0.4, 0.6, 0.4, 0.6)
    grid, grid_valid = [], []
    for row in range(3):
        for column in range(3):
            value, fraction = region(depth, row/3, (row + 1)/3, column/3, (column + 1)/3)
            grid.append(None if value is None else round(value, 4))
            grid_valid.append(round(fraction, 2))
    return dict(centre=None if centre is None else round(centre, 4), valid=round(valid, 2),
                grid=grid, grid_valid=grid_valid)


class History:
    """Successful insertions, one JSON object per line."""

    def __init__(self, path):
        self.path = os.path.expanduser(path) if path else ''

    def records(self):
        if not self.path or not os.path.isfile(self.path):
            return []
        out = []
        with open(self.path) as stream:
            for line in stream:
                try:
                    out.append(json.loads(line))
                except ValueError:
                    continue   # a damaged line never blocks a run
        return out

    def append(self, record):
        if not self.path:
            return
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        with open(self.path, 'a') as stream:
            stream.write(json.dumps(dict(time=round(time.time(), 1), **record)) + '\n')

    def reference(self, kind, side, key='seated', last=10, min_valid=0.5):
        """(median, spread, count) of the centre reading over the last successful insertions of
        this plug type from this side. Spread: half the range, 0 for one sample."""
        values = [r[key]['centre'] for r in self.records()
                  if r.get('type') == kind and r.get('side') == side and isinstance(r.get(key), dict)
                  and r[key].get('centre') is not None and r[key].get('valid', 0.0) >= min_valid][-last:]
        if not values:
            return None, None, 0
        return statistics.median(values), (max(values) - min(values))/2.0, len(values)


def correction(now, reference, spread, count, min_samples=3, max_spread=0.0015, max_correction=0.005):
    """Distance (m) to move along the camera's viewing direction so the reading matches the
    history (positive: toward what the camera sees), or (None, reason) when it must not be used."""
    if now is None or reference is None:
        return None, 'no depth reading' if now is None else 'no history yet'
    if count < min_samples:
        return None, 'only %d successful insertion(s) recorded, %d needed' % (count, min_samples)
    if spread > max_spread:
        return None, 'the history varies by +/-%.1f mm (limit %.1f): the camera does not see a fixed surface' % (
            1000*spread, 1000*max_spread)
    error = now - reference
    if not math.isfinite(error) or abs(error) > max_correction:
        return None, 'the reading is %.1f mm from the history, more than the %.1f mm a correction may be' % (
            1000*error, 1000*max_correction)
    return error, 'ok'
