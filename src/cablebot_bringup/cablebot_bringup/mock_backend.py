"""Explicit synthetic observations and motion backend; never connects to hardware."""
import math
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger, SetBool
from cablebot_interfaces.srv import MoveToPose
from cablebot_interfaces.msg import WorkspaceWaypoints, ConnectorDetection

class MockBackend(Node):
    def __init__(self):
        super().__init__('mock_backend')
        self.declare_parameter('failure_on_move', 0)
        self.declare_parameter('publish_observations', True)
        self.declare_parameter('connector_type', 'usb_a')
        self.moves = 0
        self.stopped = False
        self.workspace = self.create_publisher(WorkspaceWaypoints, '/workspace_waypoints', 10)
        self.connector = self.create_publisher(ConnectorDetection, '/cable_pose', 10)
        self.create_service(MoveToPose, '/motion/move', self.move)
        self.create_service(Trigger, '/motion/stop', self.stop)
        self.create_service(SetBool, '/motion/held_connector', self.payload)
        self.create_service(Trigger, '/motion/rearm', self.rearm)
        self.timer = self.create_timer(0.1, self.observe)
        self.get_logger().warning('MOCK backend: all observations and motion results are synthetic')

    def observe(self):
        if not self.get_parameter('publish_observations').value:
            return
        msg = WorkspaceWaypoints()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.cable_id = 'cable_1'
        msg.confidence = 1.0
        for pose, x, y in [(msg.waypoint_1,0.4,0.1),(msg.waypoint_2,0.5,-0.2)]:
            pose.position.x=x; pose.position.y=y; pose.position.z=0.35
            pose.orientation.x=1.0
        self.workspace.publish(msg)
        detection = ConnectorDetection()
        detection.header = msg.header
        detection.connector_id = 'cable_1'
        detection.connector_type = self.get_parameter('connector_type').value
        detection.confidence=1.0
        detection.grasp_pose.position.x=0.4
        detection.grasp_pose.position.y=0.1
        detection.grasp_pose.position.z=0.15
        detection.grasp_pose.orientation.w=1.0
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
