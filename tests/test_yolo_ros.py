"""Actual YOLO worker + Humble RGB-D/TF wiring on synthetic empty images.

DDS domain 90, no devices or motion. Requires optional worker dependencies.
Checks that a real-model empty result publishes debug frames and no fake poses.
"""
import os
import signal
import subprocess
import tempfile
import time
import unittest

os.environ.update(ROS_DOMAIN_ID='90', ROS_LOCALHOST_ONLY='1',
                  ROS_LOG_DIR='/tmp/cablebot-yolo-ros-logs')
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, PortDetection


class YoloRos(unittest.TestCase):
    def test_actual_worker_rgbd_and_tf_wiring_without_invented_targets(self):
        log = tempfile.TemporaryFile(mode='w+')
        proc = subprocess.Popen(['ros2', 'run', 'cablebot_perception', 'cable_pose_estimator',
                                 '--ros-args', '-p', 'detection_backend:=yolo', '-p', 'max_rate:=2.0',
                                 '-p', 'yolo_python:=' + os.environ.get('CABLEBOT_YOLO_PYTHON', '/usr/bin/python3')],
                                stdout=log, stderr=log, start_new_session=True)
        rclpy.init()
        node = rclpy.create_node('synthetic_yolo_input')
        bridge = CvBridge()
        debug, observations = [], []
        node.create_subscription(Image, '/depth/debug_image', debug.append, 10)
        for topic, kind in (('/cable_pose', ConnectorDetection), ('/port_box_pose', BoxDetection),
                            ('/port_pose', PortDetection)):
            node.create_subscription(kind, topic, observations.append, 10)
        rgb = node.create_publisher(Image, '/camera/camera/color/image_raw', qos_profile_sensor_data)
        depth = node.create_publisher(Image, '/camera/camera/aligned_depth_to_color/image_raw', qos_profile_sensor_data)
        intrinsics = node.create_publisher(CameraInfo, '/camera/camera/color/camera_info', qos_profile_sensor_data)
        static = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = 'base_link'
        transform.child_frame_id = 'synthetic_yolo_optical'
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.transform.translation.x = 0.4
        transform.transform.translation.y = 0.25
        transform.transform.translation.z = 0.8
        transform.transform.rotation.x = 1.0  # Synthetic downward camera, test domain only.
        static.sendTransform(transform)
        stamps = set()
        try:
            end = time.monotonic() + 40
            while len(debug) < 2 and time.monotonic() < end:
                self.assertIsNone(proc.poll(), 'Perception exited; inspect test output')
                stamp = node.get_clock().now().to_msg()
                stamps.add((stamp.sec, stamp.nanosec))
                info = CameraInfo(width=640, height=480)
                info.header.frame_id, info.header.stamp = transform.child_frame_id, stamp
                info.k = [615.0, 0.0, 320.0, 0.0, 615.0, 240.0, 0.0, 0.0, 1.0]
                image = bridge.cv2_to_imgmsg(np.full((480, 640, 3), 255, np.uint8), 'bgr8')
                values = bridge.cv2_to_imgmsg(np.full((480, 640), 800, np.uint16), '16UC1')
                image.header = values.header = info.header
                intrinsics.publish(info)
                rgb.publish(image)
                depth.publish(values)
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertGreaterEqual(len(debug), 2)
            self.assertEqual(observations, [])
            for msg in debug:
                self.assertEqual(msg.header.frame_id, transform.child_frame_id)
                self.assertIn((msg.header.stamp.sec, msg.header.stamp.nanosec), stamps)
                self.assertEqual((msg.width, msg.height, msg.encoding), (640, 480, 'bgr8'))
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            node.destroy_node()
            rclpy.shutdown()
            log.seek(0)
            print(log.read())
            log.close()


if __name__ == '__main__':
    unittest.main()
