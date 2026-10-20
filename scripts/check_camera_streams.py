#!/usr/bin/python3
"""Require actual camera image messages before starting an observation bag."""
import argparse
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

TOPICS = (
    '/webcam/image_raw',
    '/camera/camera/color/image_raw',
    '/camera/camera/aligned_depth_to_color/image_raw',
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=15.0)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('record_camera_preflight')
    seen = set()

    def received(topic, msg):
        if msg.width > 0 and msg.height > 0 and len(msg.data) > 0:
            seen.add(topic)

    subscriptions = [node.create_subscription(
        Image, topic, lambda msg, topic=topic: received(topic, msg),
        qos_profile_sensor_data) for topic in TOPICS]
    deadline = time.monotonic() + args.timeout
    print('Waiting for LifeCam, D435 colour and aligned-depth frames...', flush=True)
    try:
        while len(seen) != len(TOPICS) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        missing = sorted(set(TOPICS) - seen)
        if missing:
            print('Recording cancelled: no image received on:\n  ' + '\n  '.join(missing), file=sys.stderr)
            print('Keep camera bringup running in another terminal; use the same ROS_DOMAIN_ID. '
                  'Recording does not start the cameras.', file=sys.stderr)
            return 1
        print('Received real image messages from all three camera streams.', flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
