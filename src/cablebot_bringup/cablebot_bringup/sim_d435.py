"""SIMULATION ONLY: publishes rendered D435 colour and aligned depth for the fake robot.

Uses the same topics and frames as the real driver, so the real perception node runs
unchanged. It renders the table, port box and cable from the live camera TF. The cable
disappears from the table once the TCP reaches its grasp point. No real sensor behaviour
is modelled beyond simple noise, so passing here does not validate real perception.
"""
import math

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
from cablebot_interfaces.msg import ConnectorDetection, PortDetection
from cablebot_perception.cable_pose_estimator import rotation_matrix
from cablebot_perception.synthetic_scene import SyntheticScene

OPTICAL = 'camera_color_optical_frame'


def parse_scene(text):
    """'cable_x,cable_y,cable_yaw_deg,box_x,box_y,box_yaw_deg' (metres, degrees)."""
    values = [float(v) for v in text.split(',')]
    if len(values) != 6:
        raise ValueError('sim_scene needs cable x,y,yaw and box x,y,yaw')
    return values


class SimD435(Node):
    def __init__(self):
        super().__init__('sim_d435')
        self.declare_parameter('scene', '0.25,0.25,0.0,0.475,0.30,90.0')
        self.declare_parameter('cable_type', 'usb_a')
        self.declare_parameter('labels', True)
        self.declare_parameter('rate', 10.0)
        # Stand-in for the YOLO node: ground truth on /yolo/* in the optical frame, so the
        # bridge, frames and mission can be tested without the trained model.
        self.declare_parameter('fake_yolo', False)
        # Stand-in for the UR5e wrist force sensor: force z drops when the finger tips press
        # below the table (rest about -1.2 N, -3 N per mm), like the real readings.
        self.declare_parameter('fake_wrench', True)
        cx, cy, cyaw, bx, by, byaw = parse_scene(self.get_parameter('scene').value)
        cyaw = math.radians(cyaw)
        kind = self.get_parameter('cable_type').value
        self.scene = SyntheticScene([dict(tip=(cx, cy), yaw=cyaw, type=kind)], (bx, by), math.radians(byaw),
                                    labels=bool(self.get_parameter('labels').value))
        self.grasp_point = (cx - 0.028*math.cos(cyaw), cy - 0.028*math.sin(cyaw))
        self.taken = False
        self.size = (480, 640)
        self.intrinsics = (615.0, 615.0, 320.0, 240.0)
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # The real driver publishes camera_link -> optical frames; do the same.
        self.static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'camera_link', OPTICAL
        t.transform.rotation.x, t.transform.rotation.y = -0.5, 0.5
        t.transform.rotation.z, t.transform.rotation.w = -0.5, 0.5
        self.static.sendTransform(t)
        self.color = self.create_publisher(Image, '/camera/camera/color/image_raw', qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, '/camera/camera/aligned_depth_to_color/image_raw', qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, '/camera/camera/color/camera_info', qos_profile_sensor_data)
        self.fake_yolo = bool(self.get_parameter('fake_yolo').value)
        self.yolo_cable = self.create_publisher(ConnectorDetection, '/yolo/cable_pose', 10)
        self.yolo_port = self.create_publisher(PortDetection, '/yolo/port_pose', 10)
        self.plug_centre = (cx - 0.012*math.cos(cyaw), cy - 0.012*math.sin(cyaw), 0.006)
        self.kind = kind
        self.timer = self.create_timer(1.0/float(self.get_parameter('rate').value), self.publish)
        if bool(self.get_parameter('fake_wrench').value):
            self.wrench = self.create_publisher(WrenchStamped, '/force_torque_sensor_broadcaster/wrench', 10)
            self.create_timer(0.01, self.publish_wrench)
        self.get_logger().warning('SIMULATED D435: rendered images, not a real camera')

    def publish(self):
        try:
            t = self.tf.lookup_transform('base_link', OPTICAL, Time())
            tcp = self.tf.lookup_transform('base_link', 'gripper_tcp', Time()).transform.translation
        except Exception:
            return
        if not self.taken and tcp.z < 0.06 and math.dist((tcp.x, tcp.y), self.grasp_point) < 0.03:
            self.taken = True
            self.scene.take_cable(0)
        r, p = t.transform.rotation, t.transform.translation
        image, depth = self.scene.render(self.size, self.intrinsics, rotation_matrix((r.x, r.y, r.z, r.w)),
                                         np.array((p.x, p.y, p.z), np.float32))
        stamp = self.get_clock().now().to_msg()
        millimetres = np.clip(np.rint(np.nan_to_num(depth)*1000.0), 0, 65535).astype(np.uint16)
        color_msg = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        depth_msg = self.bridge.cv2_to_imgmsg(millimetres, '16UC1')
        info = CameraInfo(height=self.size[0], width=self.size[1], distortion_model='plumb_bob', d=[0.0]*5)
        fx, fy, cx, cy = self.intrinsics
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        for msg in (color_msg, depth_msg, info):
            msg.header.stamp, msg.header.frame_id = stamp, OPTICAL
        if self.fake_yolo:
            self.publish_fake_yolo(rotation_matrix((r.x, r.y, r.z, r.w)), np.array((p.x, p.y, p.z)), stamp)
        self.color.publish(color_msg)
        self.depth.publish(depth_msg)
        self.info.publish(info)

    def publish_fake_yolo(self, rotation, translation, stamp):
        """Visible ground truth as the YOLO node would publish it (optical frame, no orientation)."""
        fx, fy, cx, cy = self.intrinsics

        def optical(point):
            local = rotation.T @ (np.asarray(point, float) - translation)
            u, v = fx*local[0]/local[2] + cx, fy*local[1]/local[2] + cy
            inside = local[2] > 0.1 and 0 <= u < self.size[1] and 0 <= v < self.size[0]
            return local if inside else None

        if not self.taken:
            local = optical(self.plug_centre)
            if local is not None:
                msg = ConnectorDetection(connector_id='cable_1', connector_type=self.kind, confidence=0.9)
                msg.header.stamp, msg.header.frame_id = stamp, OPTICAL
                for pose in (msg.connector_pose, msg.grasp_pose):
                    pose.position.x, pose.position.y, pose.position.z = map(float, local)
                    pose.orientation.w = 1.0
                self.yolo_cable.publish(msg)
        s = self.scene
        for index, (kind, offset) in enumerate(s.ports):
            point = (s.box_center[0] + offset*math.cos(s.box_yaw), s.box_center[1] + offset*math.sin(s.box_yaw), s.box_top)
            local = optical(point)
            if local is None:
                continue
            msg = PortDetection(port_id='port_%d' % (index + 1), connector_type=kind, confidence=0.9)
            msg.header.stamp, msg.header.frame_id = stamp, OPTICAL
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, local)
            msg.pose.orientation.w = 1.0
            self.yolo_port.publish(msg)

    def publish_wrench(self):
        try:
            tcp = self.tf.lookup_transform('base_link', 'gripper_tcp', Time()).transform.translation
        except Exception:
            return
        press = max(0.0, 0.0 - (tcp.z - 0.010))   # finger tips 10 mm below the TCP, table top at z 0
        msg = WrenchStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'tool0_controller'
        msg.wrench.force.z = -1.2 - 3000.0*press + float(np.random.normal(0.0, 0.15))
        self.wrench.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimD435()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
