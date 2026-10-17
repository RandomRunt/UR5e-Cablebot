"""Independent seating evidence; continuous motion monitoring stays in manipulation."""
import rclpy
from rclpy.node import Node
from cablebot_interfaces.srv import VerifyConnection
from cablebot_interfaces.msg import GripperState
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped

class ConnectionVerifier(Node):
    def __init__(self):
        super().__init__('connection_verifier')
        self.inputs = [self.create_subscription(t, topic, self.on_feedback, 10) for t, topic in [
            (GripperState, '/gripper_state'), (JointState, '/joint_states'),
            (WrenchStamped, '/tcp_wrench')]]
        self.service = self.create_service(VerifyConnection, '/verify_connection', self.verify)

    def on_feedback(self, msg):
        # TODO: retain timestamped evidence with freshness/availability checks.
        pass

    def verify(self, request, response):
        response.verified = False
        response.reason = 'Seating verification is not implemented'
        return response

def main(args=None):
    rclpy.init(args=args)
    node = ConnectionVerifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
