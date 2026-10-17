"""Small OpenCV webcam publisher; calibration belongs to the workspace detector."""
import cv2
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

class Webcam(Node):
    def __init__(self):
        super().__init__('webcam')
        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('frame', 'webcam_optical_frame')
        self.capture = cv2.VideoCapture(self.get_parameter('device').value)
        if not self.capture.isOpened():
            raise RuntimeError('Cannot open webcam device')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, '/webcam/image_raw', 10)
        self.timer = self.create_timer(0.1, self.capture_frame)

    def capture_frame(self):
        ok, image = self.capture.read()
        if not ok:
            self.get_logger().warning('Webcam frame unavailable')
            return
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame').value
        self.pub.publish(msg)

    def destroy_node(self):
        self.capture.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Webcam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
