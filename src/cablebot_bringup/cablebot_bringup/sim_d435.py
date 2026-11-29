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
    """'cable_x,cable_y,cable_yaw_deg,box_x,box_y,box_yaw_deg[,box2_x,box2_y,box2_yaw_deg...]'
    (metres, degrees). Returns the first six values and a list of extra boxes."""
    values = [float(v) for v in text.split(',')]
    if len(values) < 6 or len(values) % 3:
        raise ValueError('sim_scene needs cable x,y,yaw and box x,y,yaw (then x,y,yaw per extra box)')
    extra = [((values[i], values[i + 1]), math.radians(values[i + 2])) for i in range(6, len(values), 3)]
    return values[:6], extra


class SimD435(Node):
    def __init__(self):
        super().__init__('sim_d435')
        self.declare_parameter('scene', '0.25,0.25,0.0,0.475,0.30,90.0')
        self.declare_parameter('cable_type', 'usb_a')
        # More cables on the table: 'x,y,yaw_deg,type' per cable, comma separated (e.g.
        # '0.30,0.30,20,rj45,0.28,0.10,-15,usb_a').
        self.declare_parameter('extra_cables', '')
        self.declare_parameter('labels', True)
        self.declare_parameter('rate', 10.0)
        # Stand-in for the YOLO node: ground truth on /yolo/* in the optical frame, so the
        # bridge, frames and mission can be tested without the trained model.
        self.declare_parameter('fake_yolo', False)
        self.declare_parameter('fake_yolo_cables', True)   # false: the stand-in YOLO misses every cable
        # Stand-in for the UR5e wrist force sensor: force z drops when the finger tips press
        # below the table (rest about -1.2 N, -3 N per mm), like the real readings. A held
        # plug pressing on the box top or seating in a port pushes back too (plug_force).
        self.declare_parameter('fake_wrench', True)
        # Plug tip depth below the port opening where the plug bottoms out (stand-in wrench).
        self.declare_parameter('port_seat_depth', 0.011)
        # Real table height relative to the model's (stand-in wrench; real robot: about -4.3 mm).
        self.declare_parameter('fake_table_z', 0.0)
        (cx, cy, cyaw, bx, by, byaw), extra_boxes = parse_scene(self.get_parameter('scene').value)
        cyaw = math.radians(cyaw)
        kind = self.get_parameter('cable_type').value
        cables = [dict(tip=(cx, cy), yaw=cyaw, type=kind)]
        more = [v.strip() for v in str(self.get_parameter('extra_cables').value).split(',') if v.strip()]
        if len(more) % 4:
            raise ValueError('sim_extra_cables needs x,y,yaw_deg,type per cable')
        for i in range(0, len(more), 4):
            cables.append(dict(tip=(float(more[i]), float(more[i + 1])), yaw=math.radians(float(more[i + 2])),
                               type=more[i + 3]))
        self.scene = SyntheticScene(cables, (bx, by), math.radians(byaw),
                                    labels=bool(self.get_parameter('labels').value), extra_boxes=extra_boxes)
        # Per cable: where it is gripped / where the stand-in YOLO reports the plug (28 mm
        # behind the tip, the mission's plug_tip_offset), and whether it has been picked up.
        self.cables = [dict(tip=c['tip'], type=c['type'], taken=False,
                            grasp=(c['tip'][0] - 0.028*math.cos(c['yaw']), c['tip'][1] - 0.028*math.sin(c['yaw'])))
                       for c in cables]
        self.tip_from_tcp = 0.028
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
        for index, cable in enumerate(self.cables):
            if not cable['taken'] and tcp.z < 0.06 and math.dist((tcp.x, tcp.y), cable['grasp']) < 0.03:
                cable['taken'] = True
                self.taken = True
                # Plug tip distance from where the gripper actually closed (along the plug).
                self.tip_from_tcp = math.dist((tcp.x, tcp.y), cable['tip'])
                self.scene.take_cable(index)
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

        for index, cable in enumerate(self.cables):
            if cable['taken'] or not self.get_parameter('fake_yolo_cables').value:
                continue
            local = optical((cable['grasp'][0], cable['grasp'][1], 0.006))
            if local is not None:
                msg = ConnectorDetection(connector_id='cable_%d' % (index + 1), connector_type=cable['type'], confidence=0.9)
                msg.header.stamp, msg.header.frame_id = stamp, OPTICAL
                for pose in (msg.connector_pose, msg.grasp_pose):
                    pose.position.x, pose.position.y, pose.position.z = map(float, local)
                    pose.orientation.w = 1.0
                self.yolo_cable.publish(msg)
        s = self.scene
        every = [(number, kind, offset, center, yaw) for number, (center, yaw) in enumerate(s.boxes)
                 for kind, offset in s.ports]
        for index, (number, kind, offset, center, yaw) in enumerate(every):
            point = (center[0] + offset*math.cos(yaw), center[1] + offset*math.sin(yaw), s.box_top)
            local = optical(point)
            if local is None:
                continue
            msg = PortDetection(port_id='port_%d' % (index + 1), connector_type=kind, confidence=0.9)
            msg.header.stamp, msg.header.frame_id = stamp, OPTICAL
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, local)
            msg.pose.orientation.w = 1.0
            self.yolo_port.publish(msg)

    def plug_force(self, tip):
        """Upward push (N) on a held plug tip: the box top resists it except over a port
        opening (within 1 mm), where the plug slides in with light friction until it seats."""
        s = self.scene
        h = s.box_top
        if tip[2] >= h:
            return 0.0
        depth = h - tip[2]
        for center, yaw in s.boxes:
            c, n = math.cos(yaw), math.sin(yaw)
            dx, dy = tip[0] - center[0], tip[1] - center[1]
            along, across = dx*c + dy*n, -dx*n + dy*c
            if abs(along) > s.box_size[0]/2 or abs(across) > s.box_size[1]/2:
                continue
            for _, offset in s.ports:
                if math.hypot(along - offset, across) < 0.001:
                    seat = float(self.get_parameter('port_seat_depth').value)
                    # Contact springs from the opening on (real USB-A: ~7 N over 12 mm), then the seat.
                    return 1.5 + 300.0*depth + 50000.0*max(0.0, depth - seat)
            return 50000.0*depth   # plastic box top: stiff
        return 0.0

    def publish_wrench(self):
        try:
            tcp = self.tf.lookup_transform('base_link', 'gripper_tcp', Time()).transform
            tool = self.tf.lookup_transform('base_link', 'tool0', Time()).transform.rotation
        except Exception:
            return
        p, r = tcp.translation, tcp.rotation
        table = float(self.get_parameter('fake_table_z').value)
        press = max(0.0, table - (p.z - 0.010))   # finger tips 10 mm below the TCP
        up = 3000.0*press
        if self.taken:
            # Held plug tip along TCP -x, as far from the TCP as where the gripper closed.
            tip = np.array((p.x, p.y, p.z)) + rotation_matrix((r.x, r.y, r.z, r.w)) @ np.array((-self.tip_from_tcp, 0.0, 0.0))
            up += self.plug_force(tip)
        # Sensor frame = tool0: rotate the upward base-frame force into it; -1.2 N rest offset.
        f = rotation_matrix((tool.x, tool.y, tool.z, tool.w)).T @ np.array((0.0, 0.0, up))
        f += np.random.normal(0.0, 0.15, 3)
        msg = WrenchStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'tool0_controller'
        msg.wrench.force.x, msg.wrench.force.y = float(f[0]), float(f[1])
        msg.wrench.force.z = float(f[2]) - 1.2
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
