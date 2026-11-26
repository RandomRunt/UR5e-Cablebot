"""Gripper position for the browser dashboard's workspace map.

Publishes the TCP pose in base_link on /dashboard/tcp_pose at `rate` Hz from TF
(gripper_tcp, or tool0 when the model has no gripper). One small message instead of
the whole /tf stream, which the browser would otherwise have to chain itself.
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class TcpPose(Node):
    def __init__(self):
        super().__init__('tcp_pose')
        self.declare_parameter('frame', 'base_link')
        self.declare_parameter('tcp_frames', ['gripper_tcp', 'tool0'])
        self.declare_parameter('rate', 5.0)
        self.frame = self.get_parameter('frame').value
        self.candidates = list(self.get_parameter('tcp_frames').value)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PoseStamped, '/dashboard/tcp_pose', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.publish)

    def publish(self):
        for child in self.candidates:
            try:
                t = self.tf.lookup_transform(self.frame, child, Time())
            except Exception:
                continue
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = t.header.stamp, self.frame
            p = msg.pose.position
            p.x, p.y, p.z = t.transform.translation.x, t.transform.translation.y, t.transform.translation.z
            msg.pose.orientation = t.transform.rotation
            self.pub.publish(msg)
            return


def main(args=None):
    rclpy.init(args=args)
    node = TcpPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
