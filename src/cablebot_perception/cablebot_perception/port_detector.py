# """Optional future D435 port localisation, independent of connector detection."""
# def detect_ports(rgb, depth, camera_info):
#     # TODO: identify known port IDs/types and estimate full port-mouth poses.
#     # Return PortDetection messages; never silently override registered URDF targets.
#     raise NotImplementedError('Visual port detection is not implemented')

"""YOLO port detection with aligned depth for 3D localisation."""

import numpy as np

from .connector_detector import _get_model


PORT_CLASSES = {
    "usb_a_port": "usb_a",
    "rj45_port": "rj45",
}


def detect_ports(rgb, depth_m, intrinsics, yolo_result=None):
    """Detect all visible ports and return their 3D centre positions."""
    # model = _get_model()
    # result = model(rgb, verbose=False)[0]

    model = _get_model()

    if yolo_result is None:
        result = model(rgb, verbose=False)[0]
    else:
        result = yolo_result


    detections = []

    for box in result.boxes:
        class_id = int(box.cls[0])
        confidence = float(box.conf[0])
        class_name = model.names[class_id]


        print(
            f"[PORT YOLO] {class_name} "
            f"conf={confidence:.2f}"
        )







        if class_name not in PORT_CLASSES:
            continue

        x1, y1, x2, y2 = box.xyxy[0].tolist()

        u = int((x1 + x2) / 2.0)
        v = int((y1 + y2) / 2.0)

        # Use a small patch around the port centre for more robust depth.
        # radius = 3
        # height, width = depth_m.shape[:2]

        # u1 = max(0, u - radius)
        # u2 = min(width, u + radius + 1)
        # v1 = max(0, v - radius)
        # v2 = min(height, v + radius + 1)

        # depth_patch = depth_m[v1:v2, u1:u2]

        # samples = depth_patch[
        #     np.isfinite(depth_patch) & (depth_patch > 0)
        # ]

        # if len(samples) == 0:
        #     continue

        height, width = depth_m.shape[:2]
        samples = np.array([])

        # Port centres may have invalid depth because the opening is recessed/dark.
        # Gradually expand around the YOLO centre until nearby valid depth is found.
        for radius in (3, 5, 9, 15):
            u1 = max(0, u - radius)
            u2 = min(width, u + radius + 1)
            v1 = max(0, v - radius)
            v2 = min(height, v + radius + 1)

            depth_patch = depth_m[v1:v2, u1:u2]

            samples = depth_patch[
                np.isfinite(depth_patch) & (depth_patch > 0)
            ]

            if len(samples) >= 10:
                break

        if len(samples) == 0:
            continue

        z = float(np.median(samples))

        fx, fy, cx, cy = intrinsics

        if fx <= 0 or fy <= 0:
            raise ValueError("Invalid camera intrinsics")

        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        detections.append(
            {
                "kind": PORT_CLASSES[class_name],
                "yolo_class": class_name,
                "confidence": confidence,
                "pixel": (u, v),
                "bbox": (int(x1), int(y1), int(x2), int(y2)),
                "xyz": (x, y, z),
            }
        )

    return detections
