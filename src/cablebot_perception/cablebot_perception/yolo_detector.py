"""YOLO cable and port detector (teammate's perception, vision/yolo branch).

Unchanged detection code; only the node name and topic names differ. It publishes raw
detections in the camera optical frame on /yolo/*; cable_pose_estimator (detector: yolo)
turns them into the base_link /cable_pose, /port_pose and /port_box_pose the mission reads.
"""
import cv2
import numpy as np
import message_filters
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from cablebot_interfaces.msg import ConnectorDetection, PortDetection
from .connector_detector import detect_connector, detect_black_object, run_yolo
from .port_detector import detect_ports
import threading # to fix the LAGGGG

from .black_detection import draw_roi

class CablePoseEstimator(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        defaults = dict(rgb_topic='/camera/camera/color/image_raw',
                        depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                        camera_info_topic='/camera/camera/color/camera_info',
                        enable_port_detection=True, min_confidence=0.5, cable_topic='/yolo/cable_pose',
                        port_topic='/yolo/port_pose', debug_topic='/yolo/debug_image', min_depth=0.2, max_depth=1.5,
                        detection_mode='markers', black_max_value=65, min_area=100.0)
        for key, value in defaults.items(): self.declare_parameter(key, value)
        if self.get_parameter('detection_mode').value not in ('markers', 'black'):
            raise ValueError('detection_mode must be markers or black')
        self.bridge = CvBridge()
        self.info = None
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.rgb = message_filters.Subscriber(self, Image, self.get_parameter('rgb_topic').value,
                                              qos_profile=qos_profile_sensor_data)
        self.depth = message_filters.Subscriber(self, Image, self.get_parameter('depth_topic').value,
                                                qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.rgb, self.depth], 10, 0.05)
        self.sync.registerCallback(self.on_frames)
        self.pub = self.create_publisher(ConnectorDetection, self.get_parameter('cable_topic').value, 10)
        self.port_pub = self.create_publisher(PortDetection, self.get_parameter('port_topic').value, 10)
        self.debug = self.create_publisher(Image, self.get_parameter('debug_topic').value, 10)
        # if self.get_parameter('enable_port_detection').value:
        #     raise RuntimeError('Port detector is not implemented; leave enable_port_detection=false')

        # Latest-frame processing to avoid backlog/lag
        self._frame_lock = threading.Lock()
        self._latest_frames = None
        self._stop_worker = threading.Event()

        self._worker_thread = threading.Thread(
            target=self._processing_loop,
            daemon=True,
        )
        self._worker_thread.start()

    def on_info(self, msg):
        self.info = msg

    def on_frames(self, rgb, depth):
        """Store only the newest synchronized frame pair."""
        with self._frame_lock:
            self._latest_frames = (rgb, depth)


    def _processing_loop(self):
        """Process the newest available frame pair."""
        while not self._stop_worker.is_set():
            with self._frame_lock:
                frames = self._latest_frames
                self._latest_frames = None

            if frames is None:
                self._stop_worker.wait(0.005)
                continue

            rgb, depth = frames
            self.process_frames(rgb, depth)

    def process_frames(self, rgb, depth):
        if self.info is None:
            return
        image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        values = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding == '16UC1': values = values.astype(float)*0.001
        elif depth.encoding != '32FC1': return
        if image.shape[:2] != values.shape or self.info.width != image.shape[1] or self.info.height != image.shape[0]:
            return
        # Aligned depth must use the colour optical frame/intrinsics.
        if self.info.header.frame_id != rgb.header.frame_id or depth.header.frame_id != rgb.header.frame_id:
            return
        k = self.info.k
        mode = self.get_parameter('detection_mode').value

        yolo_result = None
        if mode != 'black' or self.get_parameter('enable_port_detection').value:
            yolo_result = run_yolo(image, float(self.get_parameter('min_confidence').value))



        if mode == 'black':
            roi = [0.0, 0.0, 1.0, 1.0]
            found = detect_black_object(image, values, (k[0],k[4],k[2],k[5]), roi,
                                        self.get_parameter('black_max_value').value,
                                        self.get_parameter('min_area').value, cable_only=True)
            draw_roi(image, roi, 'full image: cable shape (type unknown)')
        else:
            found = detect_connector(image, values, (k[0],k[4],k[2],k[5]), yolo_result=yolo_result)
        if found and 0.0 <= found['xyz'][2] <= self.get_parameter('max_depth').value:
            out = ConnectorDetection()
            out.header = rgb.header
            out.connector_id = 'cable_1'
            out.connector_type = found['kind']
            out.confidence = 0.5 if mode == 'black' else float(found['confidence'])
            out.orientation_resolved = False  # Fixed pickup policy, not estimated mating roll.
            for pose in (out.connector_pose, out.grasp_pose):
                pose.position.x, pose.position.y, pose.position.z = found['xyz']
                pose.orientation.w = 1.0
            self.pub.publish(out)
            # cv2.circle(image, found['pixel'], 8, (0,255,0), 2)
            # cv2.putText(image, found['kind'], found['pixel'], cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
            x1, y1, x2, y2 = found['bbox']
            cv2.rectangle(
                image,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                3,
            )

            cv2.circle(
                image,
                found['pixel'],
                7,
                (0, 255, 255),
                -1,
            )

            cv2.putText(
                image,
                f"{found['yolo_class']} {found['confidence']:.2f}",
                (x1, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2,
            )

        if self.get_parameter('enable_port_detection').value:
            ports = detect_ports(
                image,
                values,
                (k[0], k[4], k[2], k[5]),
                yolo_result=yolo_result,
            )

            for i, port in enumerate(ports):
                if not (
                    0.0 <= port['xyz'][2]
                    <= self.get_parameter('max_depth').value
                ):
                    continue

                out = PortDetection()
                out.header = rgb.header

                out.port_id = f"port_{i + 1}"
                out.connector_type = port['kind']
                out.confidence = float(port['confidence'])

                out.pose.position.x = port['xyz'][0]
                out.pose.position.y = port['xyz'][1]
                out.pose.position.z = port['xyz'][2]
                out.pose.orientation.w = 1.0

                self.port_pub.publish(out)

                x1, y1, x2, y2 = port['bbox']

                cv2.rectangle(
                    image,
                    (x1, y1),
                    (x2, y2),
                    (255, 0, 255),
                    3,
                )

                cv2.circle(
                    image,
                    port['pixel'],
                    # 6,
                    10,
                    (0, 255, 255),
                    -1,
                )

                cv2.putText(
                    image,
                    f"{port['yolo_class']} {port['confidence']:.2f}",
                    (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 0, 255),
                    2,
                )



        debug = self.bridge.cv2_to_imgmsg(image, 'bgr8'); debug.header = rgb.header
        self.debug.publish(debug)

    def destroy_node(self):
        self._stop_worker.set()

        if self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.0)

        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CablePoseEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
