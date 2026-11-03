"""Colour-label baseline. Blue=USB-A; yellow=RJ45; gripping spot is marker centre."""
import cv2
import numpy as np

def detect_connector(rgb, depth_m, intrinsics, min_area=100.0):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    candidates = []
    for kind, low, high in [('usb_a', (95,100,60), (135,255,255)),
                            ('rj45', (20,100,80), (35,255,255))]:
        mask = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        m = cv2.moments(contour)
        u, v = int(m['m10']/m['m00']), int(m['m01']/m['m00'])
        region = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(region, [contour], -1, 255, -1)
        samples = depth_m[(region > 0) & np.isfinite(depth_m) & (depth_m > 0)]
        if len(samples) < 10:
            continue
        z = float(np.median(samples))
        fx, fy, cx, cy = intrinsics
        if fx <= 0 or fy <= 0:
            raise ValueError('Invalid camera intrinsics')
        candidates.append((area, dict(kind=kind, pixel=(u,v),
                                     xyz=((u-cx)*z/fx, (v-cy)*z/fy, z))))
    if len(candidates) != 1:
        return None  # Present exactly one labelled connector to avoid ambiguous selection.
    return candidates[0][1]


def detect_black_object(rgb, depth_m, intrinsics, roi, max_value=65, min_area=100.0, cable_only=False):
    """Deproject one dark component; kind/grasp orientation remain unknown."""
    from .black_detection import black_objects
    objects = black_objects(rgb, roi, max_value, min_area)
    if cable_only:
        from .black_detection import classify_black_shapes
        groups = classify_black_shapes(rgb, max_value, min_area)
        objects = [] if groups['unknown'] else groups['cable']
    if len(objects) != 1:
        return None
    obj = objects[0]
    region = np.zeros(depth_m.shape, np.uint8)
    cv2.drawContours(region, [obj['contour']], -1, 255, -1)
    samples = depth_m[(region > 0) & np.isfinite(depth_m) & (depth_m > 0)]
    if len(samples) < 10:
        return None
    u, v = obj['pixel']
    # A centroid can fall outside a curved cable. Require local depth on foreground.
    if not region[v, u] or not np.isfinite(depth_m[v, u]) or depth_m[v, u] <= 0:
        return None
    z = float(depth_m[v, u])
    fx, fy, cx, cy = intrinsics
    if fx <= 0 or fy <= 0:
        raise ValueError('Invalid camera intrinsics')
    return dict(kind='unknown', pixel=(u, v), xyz=((u-cx)*z/fx, (v-cy)*z/fy, z))
