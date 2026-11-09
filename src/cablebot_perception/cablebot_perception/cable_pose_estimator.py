"""Real-time D435 scene perception, published in the robot base frame.

Every processed frame gives: /port_box_pose (box top), /port_pose (each visible port),
/cable_pose (each cable, nearest the base first), /depth/debug_image, and live outlines
on /cablebot/markers for RViz. The camera pose comes from TF at each image's timestamp,
so it works from the home scan and while the eye-in-hand camera moves.
"""
import math
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from ament_index_python.packages import get_package_share_directory
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, PortDetection
from .scene_detection import Settings, detect_scene, rect_corners
from .yolo_scene import associate_yolo


def yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2))


def port_quaternion(wide_yaw):
    """Port frame: +z straight down into the port, +y along the opening's wide side."""
    # Rz(wide_yaw - 90 deg) followed by a half turn about the local x axis.
    half = (wide_yaw + math.pi/2)/2
    # q = Rz(a) * Rx(pi), with Rz(a) taking local y to the wide axis after the flip.
    return (math.cos(half), math.sin(half), 0.0, 0.0)


def rotation_matrix(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]], np.float32)


class CablePoseEstimator(Node):
    def __init__(self):
        super().__init__('cable_pose_estimator')
        defaults = dict(rgb_topic='/camera/camera/color/image_raw',
                        depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                        camera_info_topic='/camera/camera/color/camera_info',
                        frame='base_link', max_rate=10.0, tf_timeout=0.5, table_z=0.0,
                        min_depth=0.15, max_depth=1.5, box_length=0.20, box_width=0.08, box_top=0.12,
                        black_max_value=65, plug_tip_offset=0.028, default_connector_type='',
                        detection_backend='geometric', yolo_model_path='',
                        yolo_python='/usr/bin/python3', yolo_confidence=0.5,
                        yolo_image_size=640, yolo_threads=2, yolo_timeout=2.0,
                        yolo_startup_timeout=30.0, yolo_depth_tolerance=0.03)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        get = lambda name: self.get_parameter(name).value
        self.frame = get('frame')
        self.backend = get('detection_backend')
        if self.backend not in ('geometric', 'yolo'):
            raise ValueError('detection_backend must be geometric or yolo')
        if not math.isfinite(get('yolo_depth_tolerance')) or get('yolo_depth_tolerance') <= 0:
            raise ValueError('yolo_depth_tolerance must be finite and positive')
        self.detector = None
        self.warned_yolo = False
        if self.backend == 'yolo':
            from .yolo_inference import YoloDetector
            model = get('yolo_model_path') or str(
                Path(get_package_share_directory('cablebot_perception')) / 'models' / 'cablebot_yolo.pt')
            self.detector = YoloDetector(model, python=get('yolo_python'), confidence=get('yolo_confidence'),
                                         image_size=get('yolo_image_size'), threads=get('yolo_threads'),
                                         timeout=get('yolo_timeout'), startup_timeout=get('yolo_startup_timeout'))
            self.get_logger().warning('YOLO26 class association enabled; geometric pose/depth checks retained. '
                                      'Rotation robustness and physical grasp accuracy remain unverified.')
        self.settings = Settings(table_z=float(get('table_z')), min_depth=float(get('min_depth')),
                                 max_depth=float(get('max_depth')), box_size=(float(get('box_length')), float(get('box_width'))),
                                 box_top=float(get('box_top')), dark_value=int(get('black_max_value')),
                                 plug_tip_offset=float(get('plug_tip_offset')),
                                 default_connector_type=get('default_connector_type'))
        self.min_period = 1.0/float(get('max_rate'))
        self.last_processed = 0.0
        self.pending = None
        self.warned_tf = False
        self.bridge = CvBridge()
        self.info = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, get('camera_info_topic'), self.on_info, qos_profile_sensor_data)
        self.rgb = message_filters.Subscriber(self, Image, get('rgb_topic'), qos_profile=qos_profile_sensor_data)
        self.depth = message_filters.Subscriber(self, Image, get('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.rgb, self.depth], 10, 0.05)
        self.sync.registerCallback(self.on_frames)
        self.pub = self.create_publisher(ConnectorDetection, '/cable_pose', 10)
        self.box_pub = self.create_publisher(BoxDetection, '/port_box_pose', 10)
        self.port_pub = self.create_publisher(PortDetection, '/port_pose', 10)
        self.debug = self.create_publisher(Image, '/depth/debug_image', 10)
        self.markers = self.create_publisher(MarkerArray, '/cablebot/markers', 10)
        self.create_timer(0.02, self.process_pending)

    def on_info(self, msg):
        self.info = msg

    def on_frames(self, rgb, depth):
        # Newest frames only: the timer processes them once TF at their time has arrived.
        self.pending = (rgb, depth)

    def process_pending(self):
        if self.pending is None or self.info is None:
            return
        now = self.get_clock().now().nanoseconds*1e-9
        if now - self.last_processed < self.min_period:
            return
        rgb, depth = self.pending
        stamp = Time.from_msg(rgb.header.stamp)
        try:
            transform = self.tf.lookup_transform(self.frame, rgb.header.frame_id, stamp)
        except Exception as ex:
            if now - stamp.nanoseconds*1e-9 > float(self.get_parameter('tf_timeout').value):
                self.pending = None
                if not self.warned_tf:
                    self.get_logger().warning(f'No camera TF to {self.frame}: {ex}')
                    self.warned_tf = True
            return
        self.pending = None
        image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        values = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding == '16UC1':
            values = values.astype(np.float32)*0.001
        elif depth.encoding != '32FC1':
            return
        if image.shape[:2] != values.shape or self.info.width != image.shape[1] or self.info.height != image.shape[0]:
            return
        # Aligned depth must use the colour optical frame/intrinsics.
        if self.info.header.frame_id != rgb.header.frame_id or depth.header.frame_id != rgb.header.frame_id:
            return
        self.last_processed = now
        r, t = transform.transform.rotation, transform.transform.translation
        k = self.info.k
        scene = detect_scene(image, values, (k[0], k[4], k[2], k[5]), rotation_matrix((r.x, r.y, r.z, r.w)),
                             np.array((t.x, t.y, t.z), np.float32), self.settings)
        if self.detector is not None:
            try:
                detections = self.detector.predict(image)
                scene = associate_yolo(scene, detections, values, (k[0], k[4], k[2], k[5]),
                                       rotation_matrix((r.x, r.y, r.z, r.w)), (t.x, t.y, t.z),
                                       self.settings.min_depth, self.settings.max_depth,
                                       float(self.get_parameter('yolo_depth_tolerance').value))
            except RuntimeError as ex:
                if not self.warned_yolo:
                    self.get_logger().error(f'YOLO perception stopped: {ex}; restart after fixing the worker')
                    self.warned_yolo = True
                return  # No synthetic/geometric fallback after YOLO failure.
        self.publish_scene(scene, rgb.header.stamp)
        self.publish_debug(image, scene, rgb.header)

    def publish_scene(self, scene, stamp):
        box = scene['box']
        markers = MarkerArray()
        if box is not None:
            msg = BoxDetection(confidence=float(box['confidence']))
            msg.header.stamp, msg.header.frame_id = stamp, self.frame
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = *box['center'], box['top']
            o = msg.pose.orientation
            o.x, o.y, o.z, o.w = yaw_quaternion(box['yaw'])
            msg.length, msg.width = float(box['size'][0]), float(box['size'][1])
            self.box_pub.publish(msg)
        for index, port in enumerate(scene['ports']):
            msg = PortDetection(port_id='%s_%d' % (port['type'], index), connector_type=port['type'],
                                confidence=float(port['confidence']))
            msg.header.stamp, msg.header.frame_id = stamp, self.frame
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = *port['center'], port['top']
            o = msg.pose.orientation
            o.x, o.y, o.z, o.w = port_quaternion(port['yaw'])
            self.port_pub.publish(msg)
        for index, cable in enumerate(scene['cables']):
            msg = ConnectorDetection(connector_id='cable_%d' % (index + 1), connector_type=cable['type'],
                                     confidence=float(cable['confidence']), orientation_resolved=True)
            msg.header.stamp, msg.header.frame_id = stamp, self.frame
            for pose in (msg.connector_pose, msg.grasp_pose):
                pose.position.x, pose.position.y, pose.position.z = float(cable['grasp'][0]), float(cable['grasp'][1]), float(cable['z'])
                o = pose.orientation
                o.x, o.y, o.z, o.w = yaw_quaternion(cable['yaw'])
            self.pub.publish(msg)
            points = cable['outline']
            order = np.argsort(np.linalg.norm(points - cable['tip'], axis=1))
            outline = Marker(ns='cable_outline', id=index, type=Marker.SPHERE_LIST, action=Marker.ADD)
            outline.header.stamp, outline.header.frame_id = stamp, self.frame
            outline.pose.orientation.w = 1.0
            outline.scale.x = outline.scale.y = outline.scale.z = 0.006
            outline.color.r, outline.color.g, outline.color.b, outline.color.a = 1.0, 0.2, 0.8, 0.9
            outline.lifetime = Duration(seconds=1.0).to_msg()
            outline.points = [Point(x=float(p[0]), y=float(p[1]), z=float(cable['z'])) for p in points[order]]
            markers.markers.append(outline)
        if markers.markers:
            self.markers.publish(markers)

    def publish_debug(self, image, scene, header):
        for key, colour in (('box', (0, 200, 0)),):
            item = scene[key]
            if item is not None:
                image[item['mask']] = image[item['mask']]//2 + np.array(colour, np.uint8)//2
        for cable in scene['cables']:
            image[cable['mask']] = (200, 0, 200)
        for detection in scene.get('yolo', []):
            x0, y0, x1, y1 = map(int, detection['bbox'])
            colour = (0, 200, 0) if detection['accepted'] else (0, 150, 255)
            cv2.rectangle(image, (x0, y0), (x1, y1), colour, 2)
            label = '%s %.2f%s' % (detection['name'], detection['confidence'],
                                    ' pose accepted' if detection['accepted'] else ' 2D only')
            cv2.putText(image, label, (x0, max(15, y0 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1)
        y = 20
        lines = [self.backend + ': box %s' % ('%.0f%%' % (100*scene['box']['confidence']) if scene['box'] else 'not found'),
                 'ports: ' + (', '.join(p['type'] for p in scene['ports']) or 'none'),
                 'cables: ' + (', '.join(c['type'] for c in scene['cables']) or 'none')]
        for line in lines:
            cv2.putText(image, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
            y += 20
        debug = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        debug.header = header
        self.debug.publish(debug)

    def destroy_node(self):
        if self.detector is not None:
            self.detector.close()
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
        if rclpy.ok():
            rclpy.shutdown()
