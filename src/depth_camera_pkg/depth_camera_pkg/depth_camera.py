"""D435 acquisition boundary. Use upstream realsense2_camera for hardware."""
import rclpy
from rclpy.node import Node


class DepthCamera(Node):
    def __init__(self):
        super().__init__('depth_camera')
        self.declare_parameter('camera_name', 'camera')
        # This is a placeholder adapter, not a second owner of the D435 device.
        # TODO: launch realsense2_camera from bringup and validate its actual topic names.
        self.get_logger().info('depth_camera: scaffold only; implementation pending')


def main(args=None):
    rclpy.init(args=args)
    node = DepthCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
