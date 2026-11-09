"""Associate learned classes with geometric poses, preserving base-frame yaw/XYZ.

YOLO boxes alone never become motion targets. Unmatched/ambiguous geometry and
class disagreements are withheld in YOLO mode; there is no geometric fallback.
"""
import numpy as np


def project(point, intrinsics, rotation, translation):
    optical = (np.asarray(point) - np.asarray(translation)) @ np.asarray(rotation)
    if not np.isfinite(optical).all() or optical[2] <= 0:
        return None
    fx, fy, cx, cy = intrinsics
    return (float(fx * optical[0] / optical[2] + cx),
            float(fy * optical[1] / optical[2] + cy), float(optical[2]))


def associate_yolo(scene, detections, depth, intrinsics, rotation, translation,
                   min_depth=0.15, max_depth=1.5, depth_tolerance=0.03):
    """Keep one-to-one, role-consistent matches; retain geometric positions/yaws."""
    result = dict(box=scene['box'], cables=[], ports=[], yolo=detections)
    candidates = []
    for role, objects in (('connector', scene['cables']), ('port', scene['ports'])):
        for obj in objects:
            point = (*obj['grasp'], obj['z']) if role == 'connector' else (*obj['center'], obj['top'])
            pixel = project(point, intrinsics, rotation, translation)
            if pixel is None:
                continue
            u, v, z = pixel
            if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
                continue
            if role == 'connector':
                # The calibrated plane supplies grasp XYZ; require local measured
                # depth consistent with it instead of trusting a box on the table.
                x, y = int(round(u)), int(round(v))
                patch = depth[max(0, y-3):y+4, max(0, x-3):x+4]
                samples = patch[np.isfinite(patch) & (patch >= min_depth) & (patch <= max_depth)]
                if len(samples) < 10 or abs(float(np.median(samples)) - z) > depth_tolerance:
                    continue
            matches = []
            for index, detection in enumerate(detections):
                kind, detected_role = detection['name'].rsplit('_', 1)
                x0, y0, x1, y1 = detection['bbox']
                if detected_role == role and x0 <= u <= x1 and y0 <= v <= y1:
                    matches.append((index, kind))
            if len(matches) != 1:
                continue
            index, kind = matches[0]
            # Port dimensions and explicit cable labels remain independent checks.
            if (role == 'port' or obj.get('labelled', False)) and obj['type'] != kind:
                continue
            candidates.append((role, obj, index, kind))
    for role, obj, index, kind in candidates:
        if sum(c[2] == index for c in candidates) != 1:
            continue
        detection = detections[index]
        accepted = dict(obj, type=kind, confidence=min(obj['confidence'], detection['confidence']))
        result['cables' if role == 'connector' else 'ports'].append(accepted)
        detection['accepted'] = True
    return result
