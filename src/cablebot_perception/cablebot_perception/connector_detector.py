# """Colour-label baseline. Blue=USB-A; yellow=RJ45; gripping spot is marker centre."""
# import cv2
# import numpy as np

# def detect_connector(rgb, depth_m, intrinsics, min_area=100.0):
#     hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
#     candidates = []
#     for kind, low, high in [('usb_a', (95,100,60), (135,255,255)),
#                             ('rj45', (20,100,80), (35,255,255))]:
#         mask = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
#         contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
#         if not contours:
#             continue
#         contour = max(contours, key=cv2.contourArea)
#         area = cv2.contourArea(contour)
#         if area < min_area:
#             continue
#         m = cv2.moments(contour)
#         u, v = int(m['m10']/m['m00']), int(m['m01']/m['m00'])
#         region = np.zeros(mask.shape, np.uint8)
#         cv2.drawContours(region, [contour], -1, 255, -1)
#         samples = depth_m[(region > 0) & np.isfinite(depth_m) & (depth_m > 0)]
#         if len(samples) < 10:
#             continue
#         z = float(np.median(samples))
#         fx, fy, cx, cy = intrinsics
#         if fx <= 0 or fy <= 0:
#             raise ValueError('Invalid camera intrinsics')
#         candidates.append((area, dict(kind=kind, pixel=(u,v),
#                                      xyz=((u-cx)*z/fx, (v-cy)*z/fy, z))))
#     if len(candidates) != 1:
#         return None  # Present exactly one labelled connector to avoid ambiguous selection.
#     return candidates[0][1]

"""YOLO connector detection with aligned depth for 3D localisation."""

from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO


MODEL_PATH = Path(__file__).parent / "models" / "cablebot_yolo.pt"
_MODEL = None

CONNECTOR_CLASSES = {
    "usb_a_connector": "usb_a",
    "rj45_connector": "rj45",
}


def _get_model():
    """Load the YOLO model once, then reuse it for later frames."""
    global _MODEL

    if _MODEL is None:
        _MODEL = YOLO(str(MODEL_PATH))

    return _MODEL

def run_yolo(rgb, conf=0.35):
    """Run YOLO once for the current RGB frame; detections below conf are dropped."""
    model = _get_model()
    return model(rgb, device="cpu", conf=conf, verbose=False)[0]


def detect_connector(rgb, depth_m, intrinsics, min_area=100.0, yolo_result=None):
    """Detect the highest-confidence connector and return its 3D centre."""
    del min_area  # Kept in the function signature for compatibility.

    # model = _get_model()
    # result = model(rgb, verbose=False)[0]

    model = _get_model()
    if yolo_result is None:
        result = run_yolo(rgb)
    else:
        result = yolo_result

    candidates = []

    for box in result.boxes:
        class_id = int(box.cls[0])
        confidence = float(box.conf[0])
        class_name = model.names[class_id]

        if class_name not in CONNECTOR_CLASSES:
            continue

        x1, y1, x2, y2 = box.xyxy[0].tolist()

        u = int((x1 + x2) / 2.0)
        v = int((y1 + y2) / 2.0)

        # Take a small patch around the YOLO centre rather than trusting
        # one depth pixel, which may be noisy or invalid.
        radius = 3

        height, width = depth_m.shape[:2]

        u1 = max(0, u - radius)
        u2 = min(width, u + radius + 1)
        v1 = max(0, v - radius)
        v2 = min(height, v + radius + 1)

        depth_patch = depth_m[v1:v2, u1:u2]

        valid_depth = (
            np.isfinite(depth_patch)
            & (depth_patch > 0)
        )

        samples = depth_patch[valid_depth]

        if len(samples) == 0:
            continue

        z = float(np.median(samples))

        fx, fy, cx, cy = intrinsics

        if fx <= 0 or fy <= 0:
            raise ValueError("Invalid camera intrinsics")

        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        candidates.append(
            (
                confidence,
                {
                    # "kind": CONNECTOR_CLASSES[class_name],
                    # "pixel": (u, v),
                    # "xyz": (x, y, z),
                    "kind": CONNECTOR_CLASSES[class_name],
                    "yolo_class": class_name,
                    "confidence": confidence,
                    "pixel": (u, v),
                    "bbox": (int(x1), int(y1), int(x2), int(y2)),
                    "xyz": (x, y, z),
                },
            )
        )

    # if not candidates:
    #     return None

    # # If both connector types are visible, use the most confident detection.
    # candidates.sort(key=lambda candidate: candidate[0], reverse=True)

    # return candidates[0][1]

    if not candidates:
        return None

    height, width = rgb.shape[:2]
    image_centre_u = width / 2.0
    image_centre_v = height / 2.0

    def centre_distance(candidate):
        detection = candidate[1]
        u, v = detection["pixel"]

        return (
            (u - image_centre_u) ** 2
            + (v - image_centre_v) ** 2
        )

    return min(candidates, key=centre_distance)[1]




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
