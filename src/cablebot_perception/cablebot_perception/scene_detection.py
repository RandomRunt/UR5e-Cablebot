"""D435 scene perception without ROS: port box, ports and cables in the robot base frame.

The port box is found from DEPTH (a raised block of known size), so it works at the
long range of the home scan and for any box orientation. Cables lie too flat for depth
at that range, so they are found from COLOUR (dark, or carrying a coloured type label)
and projected onto the table plane. Ports are dark or recessed rectangles on the box
top; they need the close view taken from above the box.

These are geometric heuristics with tunable thresholds. Curled or touching cables and
dark marks on the table can defeat them, so check /depth/debug_image on the real bench.
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class Settings:
    table_z: float = 0.0            # m, table height in the base frame
    workspace: tuple = (-0.2, 0.9, -0.3, 0.75)  # x min/max, y min/max in the base frame
    min_depth: float = 0.15
    max_depth: float = 1.5
    # Port box (team, 2026-11-04: top surface 120 mm above the table).
    box_size: tuple = (0.20, 0.08)  # m, top face length x width
    box_top: float = 0.12
    box_size_tolerance: float = 0.035
    box_top_tolerance: float = 0.04
    # Cables.
    dark_value: int = 65            # HSV V at or below this counts as cable
    # Also cable: darker than this fraction of the TABLE's own colour in at least one colour
    # channel (table colour = median of the pixels at table height in this image). Follows the
    # lighting and white balance, and a shadow on the table (all channels dimmed alike, about
    # 0.65 measured) stays out while a black cable (0.2-0.4 measured) is in. 0 = off.
    dark_table_ratio: float = 0.5
    table_band: float = 0.015       # m, |height| of the pixels used for the table colour
    cable_min_length: float = 0.06
    cable_max_length: float = 1.5
    cable_min_aspect: float = 4.0
    cable_max_height: float = 0.05  # m; anything higher is not a cable on the table
    cable_plane_z: float = 0.005    # m above the table, used to project cable pixels
    plug_window: float = 0.03       # m from a cable end used to measure plug width
    tip_axis_window: float = 0.05   # m from the tip used for the plug direction
    plug_tip_offset: float = 0.028  # m, grasp point behind the plug tip (TCP to tip)
    plug_center_height: float = 0.005
    default_connector_type: str = ''  # used when a cable carries no colour label
    # Colour labels on the plug: name -> (HSV low, HSV high).
    labels: dict = field(default_factory=lambda: {
        'usb_a': ((95, 100, 60), (135, 255, 255)), 'rj45': ((22, 150, 120), (35, 255, 255))})
    # Ports: (long side min/max, short side min/max) in metres.
    ports: dict = field(default_factory=lambda: {
        'usb_a': ((0.009, 0.020), (0.0025, 0.0085)), 'rj45': ((0.010, 0.022), (0.0085, 0.019))})
    port_edge_margin: float = 0.004
    port_dark_ratio: float = 0.6    # darker than this fraction of the box top brightness
    port_recess: float = 0.006      # m below the top also counts as an opening


def normalise_axis(angle):
    """Angle of an undirected axis in (-pi/2, pi/2]."""
    angle = math.atan2(math.sin(angle), math.cos(angle))
    if angle > math.pi/2:
        angle -= math.pi
    elif angle <= -math.pi/2:
        angle += math.pi
    return angle


def pixel_rays(shape, intrinsics):
    """Optical-frame rays (z = 1) for every pixel."""
    fx, fy, cx, cy = intrinsics
    if fx <= 0 or fy <= 0:
        raise ValueError('Invalid camera intrinsics')
    v, u = np.indices(shape[:2], dtype=np.float32)
    return np.dstack(((u - cx)/fx, (v - cy)/fy, np.ones(shape[:2], np.float32)))


def rect_metric(points):
    """minAreaRect of Nx2 metric points: centre, (long, short), long-axis angle."""
    (cx, cy), (a, b), angle = cv2.minAreaRect(np.asarray(points, np.float32)*1000.0)
    angle = math.radians(angle)
    if a < b:
        a, b = b, a
        angle += math.pi/2
    return (cx/1000.0, cy/1000.0), (a/1000.0, b/1000.0), normalise_axis(angle)


def rect_corners(center, size, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    half = np.array([[size[0], size[1]], [size[0], -size[1]], [-size[0], -size[1]], [-size[0], size[1]]])/2.0
    return np.column_stack((center[0] + c*half[:, 0] - s*half[:, 1], center[1] + s*half[:, 0] + c*half[:, 1]))


def to_local(xy, center, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = xy[..., 0] - center[0], xy[..., 1] - center[1]
    return c*dx + s*dy, -s*dx + c*dy


def _largest_components(mask, min_pixels):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    return [(labels == i) for i in range(1, count) if stats[i, cv2.CC_STAT_AREA] >= min_pixels]


def find_box(points, settings):
    """The best-matching port box top, or None (see find_boxes)."""
    boxes = find_boxes(points, settings)
    return max(boxes, key=lambda b: b['confidence']) if boxes else None


def find_boxes(points, settings):
    """Every port box top in base-frame points, nearest the robot base first.

    Each box must be a separate block: two boxes touching each other merge into one
    region of the wrong size and are not reported."""
    height = points[..., 2] - settings.table_z
    x0, x1, y0, y1 = settings.workspace
    valid = (np.isfinite(height) & (points[..., 0] > x0) & (points[..., 0] < x1)
             & (points[..., 1] > y0) & (points[..., 1] < y1))
    tolerance = settings.box_top_tolerance
    top = valid & (height > settings.box_top - tolerance) & (height < settings.box_top + tolerance)
    top = cv2.morphologyEx(top.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    boxes = []
    for component in _largest_components(top, 40):
        xy = points[component][:, :2]
        center, size, yaw = rect_metric(xy)
        error = max(abs(size[0] - settings.box_size[0]), abs(size[1] - settings.box_size[1]))
        if error > settings.box_size_tolerance:
            continue
        # Fill: fraction of the rectangle's cells actually covered by measured points.
        cell = 0.004
        lx, ly = to_local(xy, center, yaw)
        cells = len(set(zip((lx/cell).astype(int).tolist(), (ly/cell).astype(int).tolist())))
        fill = cells*cell*cell/max(size[0]*size[1], 1e-6)
        if fill < 0.5:
            continue
        confidence = float(np.clip(min(fill, 1.0)*(1.0 - error/settings.box_size_tolerance/2.0), 0.0, 1.0))
        boxes.append(dict(center=center, yaw=yaw, size=size, top=float(np.median(points[component][:, 2])),
                          confidence=confidence, mask=component))
    boxes.sort(key=lambda b: float(np.hypot(b['center'][0], b['center'][1])))
    return boxes


def find_ports(value, points, box, settings):
    """Port openings on the box top. Each: type, centre, wide-axis yaw, size."""
    if box is None:
        return []
    lx, ly = to_local(points[..., :2], box['center'], box['yaw'])
    margin = settings.port_edge_margin
    inside = (np.abs(np.nan_to_num(lx, nan=9.0)) < box['size'][0]/2 - margin) & (
        np.abs(np.nan_to_num(ly, nan=9.0)) < box['size'][1]/2 - margin)
    if inside.sum() < 50:
        return []
    near_top = np.nan_to_num(points[..., 2], nan=-9.0) > box['top'] - 0.03
    surface = inside & near_top
    if surface.sum() < 50:
        return []
    brightness = float(np.median(value[surface]))
    recessed = np.nan_to_num(points[..., 2], nan=9.0) < box['top'] - settings.port_recess
    opening = inside & ((value < settings.port_dark_ratio*brightness) | (recessed & near_top))
    opening = cv2.morphologyEx(opening.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0
    found = []
    for component in _largest_components(opening, 6):
        center, size, yaw = rect_metric(points[component][:, :2])
        for kind, (long_side, short_side) in settings.ports.items():
            if long_side[0] <= size[0] <= long_side[1] and short_side[0] <= size[1] <= short_side[1]:
                found.append(dict(type=kind, center=center, yaw=yaw, size=size, top=box['top'], confidence=0.8))
                break
    return found


def _end_points(xy):
    """The two points of a thin shape farthest apart (via its convex hull)."""
    hull = cv2.convexHull(np.asarray(xy, np.float32)*1000.0)[:, 0, :]/1000.0
    if len(hull) < 2:
        return None
    d = np.linalg.norm(hull[:, None, :] - hull[None, :, :], axis=2)
    i, j = np.unravel_index(np.argmax(d), d.shape)
    return hull[i], hull[j], float(d[i, j])


def find_cables(image, value, points, rays, rotation, translation, box, settings, dark=None):
    """Cables on the table: plug tip, direction and grasp point. Sorted nearest the base first.
    box: one port box or a list of them (their footprints are not cables).

    dark (list): if given, receives every cable-coloured pixel's table position (subsampled),
    before any shape test, for the YOLO plug-direction fallback."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    label_masks = {name: cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8)) > 0
                   for name, (low, high) in settings.labels.items()}
    # A label colour covering much of the image is the table itself, not a label.
    label_masks = {name: mask for name, mask in label_masks.items() if mask.mean() < 0.05}
    foreground = value <= settings.dark_value
    height = points[..., 2] - settings.table_z
    if settings.dark_table_ratio > 0:
        table = np.abs(np.nan_to_num(height, nan=1.0)) < settings.table_band
        if table.sum() >= 2000:
            colour = np.maximum(np.median(image[table], axis=0), 1.0)
            foreground |= (image.astype(np.float32)/colour).min(axis=2) <= settings.dark_table_ratio
    for mask in label_masks.values():
        foreground |= mask
    foreground &= ~(np.nan_to_num(height, nan=0.0) > settings.cable_max_height)
    foreground = cv2.morphologyEx(foreground.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    # Project every foreground pixel onto the plane just above the table.
    world = rays @ rotation.T
    denominator = world[..., 2]
    plane = settings.table_z + settings.cable_plane_z
    with np.errstate(divide='ignore', invalid='ignore'):
        scale = (plane - translation[2])/denominator
    ground = np.dstack((translation[0] + scale*world[..., 0], translation[1] + scale*world[..., 1]))
    x0, x1, y0, y1 = settings.workspace
    foreground &= (scale > 0) & (ground[..., 0] > x0) & (ground[..., 0] < x1) & (ground[..., 1] > y0) & (ground[..., 1] < y1)
    boxes = [] if box is None else (list(box) if isinstance(box, (list, tuple)) else [box])
    for box in boxes:
        # Exclude each box footprint plus a margin (its dark side faces and shadow).
        lx, ly = to_local(ground, box['center'], box['yaw'])
        reach = 0.03
        foreground &= ~((np.abs(lx) < box['size'][0]/2 + reach) & (np.abs(ly) < box['size'][1]/2 + reach))
    if dark is not None:
        pixels = ground[foreground]
        dark.extend(pixels[:: max(1, len(pixels)//6000)])
    cables = []
    for component in _largest_components(foreground, 12):
        xy = ground[component]
        ends = _end_points(xy)
        if ends is None:
            continue
        first, second, length = ends
        if not settings.cable_min_length <= length <= settings.cable_max_length:
            continue
        # Ground area of one pixel, from the camera height over the optical scale.
        pixel_area = (abs(translation[2] - plane)*np.linalg.norm(rays[0, 1] - rays[0, 0]))**2
        area = component.sum()*pixel_area
        if length/max(area/length, 1e-4) < settings.cable_min_aspect:
            continue

        def end_width(end):
            return ((np.linalg.norm(xy - end, axis=1) < settings.plug_window).sum()*pixel_area)/settings.plug_window

        def end_label(end):
            near = np.linalg.norm(ground - end, axis=2) < settings.plug_window*1.5
            counts = {name: int((mask & near).sum()) for name, mask in label_masks.items()}
            if not counts:
                return None, 0
            name = max(counts, key=counts.get)
            return (name, counts[name]) if counts[name] >= 4 else (None, 0)

        def clipped(end):
            # A cable leaving the image has a cut end there, which is not a plug.
            rows, columns = np.nonzero(component)
            nearest = int(np.argmin(np.linalg.norm(xy - end, axis=1)))
            height_px, width_px = component.shape
            if (rows[nearest] < 3 or columns[nearest] < 3
                    or rows[nearest] >= height_px - 3 or columns[nearest] >= width_px - 3):
                return True
            # Nor is an end hidden behind a port box.
            for box in boxes:
                lx, ly = to_local(end, box['center'], box['yaw'])
                if abs(lx) < box['size'][0]/2 + 0.04 and abs(ly) < box['size'][1]/2 + 0.04:
                    return True
            return False

        cut = [clipped(first), clipped(second)]
        if all(cut):
            continue
        labels = [end_label(first), end_label(second)]
        widths = [end_width(first), end_width(second)]
        if any(cut):
            # The visible end of a cut piece is a plug only if labelled or wider than the
            # rest; otherwise this is just the tail of a cable passing behind something.
            tip_index = 1 if cut[0] else 0
            if not labels[tip_index][0] and widths[tip_index] < 1.25*area/length:
                continue
            confidence = 0.9 if labels[tip_index][0] else 0.7
        elif bool(labels[0][0]) != bool(labels[1][0]):
            tip_index = 0 if labels[0][0] else 1      # Only one labelled end: that is the plug.
            confidence = 0.95
        elif max(widths) >= 1.15*min(widths):
            tip_index = int(np.argmax(widths))        # The plug is wider than the cable.
            confidence = 0.8
        else:
            # Same width at both ends: take the end nearer the robot, reproducibly.
            tip_index = int(np.linalg.norm(second) < np.linalg.norm(first))
            confidence = 0.6
        tip = second if tip_index else first
        near_tip = xy[np.linalg.norm(xy - tip, axis=1) < settings.tip_axis_window]
        if len(near_tip) < 3:
            continue
        mean = near_tip.mean(axis=0)
        _, _, vt = np.linalg.svd(near_tip - mean, full_matrices=False)
        direction = vt[0]
        if np.dot(tip - mean, direction) < 0:
            direction = -direction
        # The farthest point is a plug corner: use the plug's centre line for the tip.
        along = (near_tip - mean) @ direction
        tip = mean + direction*float(along.max())
        grasp = tip - direction*settings.plug_tip_offset
        kind = labels[tip_index][0] or settings.default_connector_type or 'unknown'
        cables.append(dict(tip=tip, yaw=float(math.atan2(direction[1], direction[0])), grasp=grasp,
                           z=settings.table_z + settings.plug_center_height, type=kind,
                           labelled=bool(labels[tip_index][0]), confidence=confidence, length=length,
                           outline=xy[:: max(1, len(xy)//60)], mask=component))
    cables.sort(key=lambda c: float(np.linalg.norm(c['grasp'])))
    return cables


def detect_scene(image, depth_m, intrinsics, rotation, translation, settings=None):
    """Find box, ports and cables. rotation/translation map optical-frame points to base."""
    settings = settings or Settings()
    if image.shape[:2] != depth_m.shape:
        raise ValueError('Colour and depth must be aligned')
    rays = pixel_rays(image.shape, intrinsics)
    rotation = np.asarray(rotation, np.float32)
    translation = np.asarray(translation, np.float32)
    depth = np.where((depth_m >= settings.min_depth) & (depth_m <= settings.max_depth), depth_m, np.nan).astype(np.float32)
    points = (rays*depth[..., None]) @ rotation.T + translation
    value = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)[..., 2]
    boxes = find_boxes(points, settings)
    dark = []
    cables = find_cables(image, value, points, rays, rotation, translation, boxes, settings, dark)
    ports = [port for box in boxes for port in find_ports(value, points, box, settings)]
    # box: the one nearest the robot base (kept for single-box callers); boxes: all of them.
    return dict(box=boxes[0] if boxes else None, boxes=boxes, ports=ports, cables=cables,
                dark=np.asarray(dark, float).reshape(-1, 2))


def local_plug_direction(dark, plug, window=0.05, body=0.10, min_points=15):
    """Plug direction from the cable-coloured pixels around a plug position (fallback).

    The axis is the main direction of the dark pixels within `window` of the plug; it points
    away from the cable body (the dark pixels within `body`, which lie mostly on the cable
    side). Returns yaw (rad) or None."""
    dark = np.asarray(dark, float).reshape(-1, 2)
    if len(dark) < min_points:
        return None
    distance = np.linalg.norm(dark - plug, axis=1)
    near = dark[distance < window]
    if len(near) < min_points:
        return None
    _, singular, vt = np.linalg.svd(near - near.mean(axis=0), full_matrices=False)
    if singular[0] < 1.5*max(singular[1], 1e-9):
        return None   # no clear direction (a blob, not a cable)
    axis = vt[0]
    around = dark[distance < body]
    if abs(np.dot(around.mean(axis=0) - plug, axis)) < 0.005:
        return None   # cable body not on one side: cannot tell the tip
    if np.dot(around.mean(axis=0) - plug, axis) > 0:
        axis = -axis
    return float(math.atan2(axis[1], axis[0]))
