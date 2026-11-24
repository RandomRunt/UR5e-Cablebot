#!/usr/bin/env python3

import cv2
import rclpy
from rclpy.node import Node
import numpy as np

from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from cablebot_perception.connector_detector import run_yolo


PORT_CLASSES = {
    "usb_a_port",
    "rj45_port",
}


class HSVPortDebug(Node):
    def __init__(self):
        super().__init__("hsv_port_debug")

        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image,
            "/camera/camera/color/image_raw",
            self.callback,
            10,
        )

        cv2.namedWindow("Port ROI")
        cv2.namedWindow("HSV Mask")
        cv2.namedWindow("Edges")
        cv2.namedWindow("Contour Angle")
        cv2.namedWindow("USB Aligned Mask")

        cv2.createTrackbar("H min", "HSV Mask", 0, 179, lambda x: None)
        cv2.createTrackbar("H max", "HSV Mask", 179, 179, lambda x: None)

        cv2.createTrackbar("S min", "HSV Mask", 0, 255, lambda x: None)
        cv2.createTrackbar("S max", "HSV Mask", 255, 255, lambda x: None)

        cv2.createTrackbar("V min", "HSV Mask", 0, 255, lambda x: None)
        cv2.createTrackbar("V max", "HSV Mask", 255, 255, lambda x: None)

        self.last_roi = None
        self.last_port_type = None
        self.timer = self.create_timer(0.03, self.update_display)

    def callback(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        result = run_yolo(image)

        for box in result.boxes:
            cls_id = int(box.cls.item())
            name = result.names[cls_id]

            if name not in PORT_CLASSES:
                continue

            confidence = float(box.conf.item())

            if confidence < 0.50:
                continue

            x1, y1, x2, y2 = map(
                int,
                box.xyxy[0].tolist(),
            )

            roi = image[y1:y2, x1:x2]

            if roi.size == 0:
                continue

            self.last_port_type = name
            self.last_roi = roi.copy()

            break

    def update_display(self):
        if self.last_roi is None:
            cv2.waitKey(1)
            return

        roi = self.last_roi.copy()
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        h_min = cv2.getTrackbarPos("H min", "HSV Mask")
        h_max = cv2.getTrackbarPos("H max", "HSV Mask")
        s_min = cv2.getTrackbarPos("S min", "HSV Mask")
        s_max = cv2.getTrackbarPos("S max", "HSV Mask")
        v_min = cv2.getTrackbarPos("V min", "HSV Mask")
        v_max = cv2.getTrackbarPos("V max", "HSV Mask")

        mask = cv2.inRange(
            hsv,
            (h_min, s_min, v_min),
            (h_max, s_max, v_max),
        )


        h, w = roi.shape[:2]

        margin_x = int(w * 0.15)
        margin_y = int(h * 0.15)

        inner = roi[
            margin_y:h - margin_y,
            margin_x:w - margin_x
        ]

        gray = cv2.cvtColor(inner, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 50, 150)

        kernel = cv2.getStructuringElement(
            cv2.MORPH_RECT,
            (3, 3),
        )

        closed_edges = cv2.morphologyEx(
            edges,
            cv2.MORPH_CLOSE,
            kernel,
            iterations=1,
        )
    
        contours, _ = cv2.findContours(
            closed_edges,
            cv2.RETR_LIST,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        contour_view = inner.copy()

        if contours:
            contours = sorted(
                contours,
                key=cv2.contourArea,
                reverse=True,
            )

            for contour in contours[:5]:
                area = cv2.contourArea(contour)

                if area < 50:
                    continue

                rect = cv2.minAreaRect(contour)
                box = cv2.boxPoints(rect)
                box = box.astype(int)

                cv2.drawContours(
                    contour_view,
                    [box],
                    0,
                    (0, 255, 0),
                    2,
                )

                # Find the longest edge of the rotated rectangle
                box_float = box.astype(np.float32)

                edge_vectors = [
                    box_float[(i + 1) % 4] - box_float[i]
                    for i in range(4)
                ]

                edge_lengths = [
                    np.linalg.norm(edge)
                    for edge in edge_vectors
                ]

                longest_edge = edge_vectors[int(np.argmax(edge_lengths))]

                dx = longest_edge[0]
                dy = longest_edge[1]

                # Basic rectangle-axis angle.
                # This is only 0-180 degrees because rectangle geometry
                # cannot distinguish 0 from 180 yet.
                axis_angle = np.degrees(np.arctan2(dy, dx)) % 180


                # -----------------------------
                # PORT-SPECIFIC ORIENTATION
                # -----------------------------

                if self.last_port_type == "usb_a_port":

                    # Crop HSV mask to the same inner region used for edges.
                    mask_inner = mask[
                        margin_y:h - margin_y,
                        margin_x:w - margin_x
                    ]

                    mh, mw = mask_inner.shape[:2]
                    centre = (mw / 2.0, mh / 2.0)

                    # Rotate the mask so the detected USB axis becomes horizontal.
                    rotation_matrix = cv2.getRotationMatrix2D(
                        centre,
                        axis_angle,
                        1.0,
                    )

                    aligned_mask = cv2.warpAffine(
                        mask_inner,
                        rotation_matrix,
                        (mw, mh),
                        flags=cv2.INTER_NEAREST,
                        borderValue=0,
                    )

                    # Ignore the outside edges of the port crop.
                    x0 = int(mw * 0.20)
                    x1 = int(mw * 0.80)
                    y0 = int(mh * 0.15)
                    y1 = int(mh * 0.85)

                    core = aligned_mask[y0:y1, x0:x1]

                    # Compare dark-mask coverage in the top and bottom halves.
                    split = core.shape[0] // 2

                    top_half = core[:split, :]
                    bottom_half = core[split:, :]

                    top_ratio = np.count_nonzero(top_half) / top_half.size
                    bottom_ratio = np.count_nonzero(bottom_half) / bottom_half.size

                    label = (
                        f"USB axis {axis_angle:.1f} "
                        f"| T:{top_ratio:.2f} B:{bottom_ratio:.2f}"
                    )

                    cv2.imshow("USB Aligned Mask", aligned_mask)

                elif self.last_port_type == "rj45_port":

                    # RJ45:
                    # Do NOT trust this as the final orientation yet.
                    # We will replace this with RJ45-specific logic
                    # using its internal contacts / latch geometry.
                    angle = axis_angle

                    label = f"RJ45 axis: {angle:.1f} deg"


                else:
                    angle = axis_angle
                    label = f"{angle:.1f} deg"


                cv2.putText(
                    contour_view,
                    label,
                    (5, 20),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 0, 255),
                    1,
                )

                break

        cv2.imshow("Port ROI", roi)
        cv2.imshow("HSV Mask", mask)
        cv2.imshow("Edges", closed_edges)
        cv2.imshow("Contour Angle", contour_view)
        cv2.waitKey(1)


def main():
    rclpy.init()

    node = HSVPortDebug()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == "__main__":
    main()


