"""Architecture stub: no hardware commands or fabricated detections."""
import rclpy
from rclpy.node import Node


class StaticFrames(Node):
    def __init__(self):
        super().__init__('static_frames')
        self.declare_parameter('fixture_registration_file', '')
        # TODO: publish calibrated base-to-fixture transform with StaticTransformBroadcaster.
        # URDF fixed port/tool joints belong to robot_state_publisher; do not duplicate TF.
        self.get_logger().info('static_frames: scaffold only; implementation pending')


def main(args=None):
    rclpy.init(args=args)
    node = StaticFrames()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
