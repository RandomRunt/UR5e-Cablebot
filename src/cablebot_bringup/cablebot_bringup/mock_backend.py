"""Explicit synthetic observations and motion backend; never connects to hardware."""
import math
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger, SetBool
from cablebot_interfaces.srv import MoveToNamed, MoveToPose
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, PortDetection

class MockBackend(Node):
    def __init__(self):
        super().__init__('mock_backend')
        self.declare_parameter('failure_on_move', 0)
        self.declare_parameter('publish_observations', True)
        self.declare_parameter('connector_type', 'usb_a')
        # serve_motion:=false publishes ONLY synthetic observations, so the real
        # MoveIt motion endpoint (fake or real robot) can run the mission.
        self.declare_parameter('serve_motion', True)
        self.declare_parameter('grasp', [0.25, 0.25, 0.015])
        self.declare_parameter('box', [0.475, 0.30, 0.12])  # top-face centre
        # Optional plug direction: detection +x = plug tip direction (rad, base yaw).
        self.declare_parameter('orientation_resolved', False)
        self.declare_parameter('cable_yaw', 0.0)
        self.moves = 0
        self.stopped = False
        self.box = self.create_publisher(BoxDetection, '/port_box_pose', 10)
        self.port = self.create_publisher(PortDetection, '/port_pose', 10)
        self.connector = self.create_publisher(ConnectorDetection, '/cable_pose', 10)
        if self.get_parameter('serve_motion').value:
            self.create_service(MoveToPose, '/motion/move', self.move)
            self.create_service(Trigger, '/motion/stop', self.stop)
            self.create_service(SetBool, '/motion/held_connector', self.payload)
            self.create_service(Trigger, '/motion/rearm', self.rearm)
            self.create_service(MoveToNamed, '/motion/named', self.named)
            self.create_service(SetBool, '/motion/insertion_contact', self.contact)
            # Synthetic URDF port frames (upward-facing: +z = down into the port).
            self.static = StaticTransformBroadcaster(self)
            frames = []
            for name, y in (('port_usb_a', 0.33), ('port_rj45', 0.27)):
                t = TransformStamped()
                t.header.frame_id = 'base_link'
                t.header.stamp = self.get_clock().now().to_msg()
                t.child_frame_id = name
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = 0.425, y, 0.10
                t.transform.rotation.x = 1.0  # 180 deg about x
                frames.append(t)
            self.static.sendTransform(frames)
        self.timer = self.create_timer(0.1, self.observe)
        self.get_logger().warning('MOCK backend: observations%s are synthetic' % (' and motion results' if self.get_parameter('serve_motion').value else ''))

    def observe(self):
        if not self.get_parameter('publish_observations').value:
            return
        stamp = self.get_clock().now().to_msg()
        box = BoxDetection(length=0.2, width=0.08, confidence=1.0)
        box.header.frame_id, box.header.stamp = 'base_link', stamp
        box.pose.position.x, box.pose.position.y, box.pose.position.z = self.get_parameter('box').value
        box.pose.orientation.w = 1.0
        self.box.publish(box)
        x, y, z = self.get_parameter('box').value
        for kind, offset in (('usb_a', -0.05), ('rj45', 0.05)):
            port = PortDetection(port_id=kind, connector_type=kind, confidence=1.0)
            port.header = box.header
            port.pose.position.x, port.pose.position.y, port.pose.position.z = x, y + offset, z
            port.pose.orientation.x = 1.0  # 180 deg about x: +z points down into the port
            port.pose.orientation.w = 0.0
            self.port.publish(port)
        detection = ConnectorDetection()
        detection.header = box.header
        detection.connector_id = 'cable_1'
        detection.connector_type = self.get_parameter('connector_type').value
        detection.confidence=1.0
        (detection.grasp_pose.position.x, detection.grasp_pose.position.y,
         detection.grasp_pose.position.z) = self.get_parameter('grasp').value
        yaw = float(self.get_parameter('cable_yaw').value)
        detection.grasp_pose.orientation.z = math.sin(yaw / 2)
        detection.grasp_pose.orientation.w = math.cos(yaw / 2)
        detection.orientation_resolved = bool(self.get_parameter('orientation_resolved').value)
        detection.connector_pose = detection.grasp_pose
        self.connector.publish(detection)

    def move(self, request, response):
        self.moves += 1
        p=request.target.pose.position; q=request.target.pose.orientation
        valid = (request.target.header.frame_id == 'base_link' and
                 all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and
                 sum(v*v for v in (q.x,q.y,q.z,q.w)) > 1e-8)
        response.success = valid and not self.stopped and self.moves != self.get_parameter('failure_on_move').value
        response.fraction = 1.0 if response.success else 0.0
        response.reason = 'MOCK accepted; no actual planning/motion' if response.success else 'MOCK failure'
        self.get_logger().info(f'MOCK move #{self.moves}: execute={request.execute}, cartesian={request.cartesian}, xyz={p.x,p.y,p.z}')
        return response

    def named(self, request, response):
        response.success = not self.stopped and request.name == 'home'
        response.reason = 'MOCK named target; no motion' if response.success else 'MOCK failure'
        self.get_logger().info(f'MOCK named {request.name}: execute={request.execute}')
        return response

    def contact(self, request, response):
        response.success = True
        response.message = f'MOCK insertion contact allowed={request.data}'
        return response

    def stop(self, request, response):
        self.stopped=True
        response.success=True; response.message='MOCK stop'
        return response

    def rearm(self, request, response):
        self.stopped=False
        response.success=True; response.message='MOCK stop latch cleared'
        return response

    def payload(self, request, response):
        response.success=True; response.message=f'MOCK payload attached={request.data}'
        return response

def main(args=None):
    rclpy.init(args=args)
    node=MockBackend()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
