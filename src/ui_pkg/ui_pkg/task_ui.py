"""Architecture stub: no hardware commands or fabricated detections."""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from cablebot_interfaces.action import ExecuteTask
from std_msgs.msg import String

class TaskUi(Node):
    def __init__(self):
        super().__init__('task_ui')
        self.status_sub = self.create_subscription(String, '/task_status', lambda msg: self.get_logger().info(msg.data), 10)
        self.client = ActionClient(self, ExecuteTask, '/execute_task')
        # TODO: CLI inputs and explicit goal submission; never start a mission on launch.
        self.get_logger().info('task_ui: scaffold only; implementation pending')


def main(args=None):
    rclpy.init(args=args)
    node = TaskUi()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
