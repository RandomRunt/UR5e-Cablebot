"""Webcam marker centroids -> calibrated table-plane waypoints."""
import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cablebot_interfaces.msg import WorkspaceWaypoints
from .vision import marker, project
from cablebot_perception.black_detection import classify_black_shapes

class PortLocator(Node):
    def __init__(self):
        super().__init__('port_locator')
        for name, value in dict(calibration_file='', frame='base_link', waypoint_z=0.35,
                                fixture_offset=[0.0, -0.15], min_area=100.0,
                                detection_mode='markers', black_max_value=65,
                                cable_min_aspect=4.0, fixture_max_aspect=2.0,
                                fixture_min_fill=0.7,
                                tool_quaternion=[1.0, 0.0, 0.0, 0.0]).items():
            self.declare_parameter(name, value)
        if self.get_parameter('detection_mode').value not in ('markers', 'black'):
            raise ValueError('detection_mode must be markers or black')
        self.bridge = CvBridge()
        self.matrix = None
        filename = self.get_parameter('calibration_file').value
        if filename:
            with open(filename) as file:
                data = json.load(file)
            if data['frame'] != self.get_parameter('frame').value:
                raise ValueError('Calibration frame differs from waypoint frame')
            self.matrix = np.asarray(data['homography'], dtype=float).reshape(3, 3)
            # Homography is only valid for this image geometry and fixed camera pose.
            self.image_size = tuple(data['image_size'])
            self.bounds = np.asarray(data['pixel_points'], dtype=np.float32)
        self.pub = self.create_publisher(WorkspaceWaypoints, '/workspace_waypoints', 10)
        self.debug = self.create_publisher(Image, '/webcam/debug_image', 10)
        self.pixels = self.create_publisher(String, '/webcam/detections', 10)
        self.create_subscription(Image, '/webcam/image_raw', self.on_image, qos_profile_sensor_data)
        if self.matrix is None:
            self.get_logger().warning('No table calibration: pixel/debug outputs only; no robot waypoints')

    def on_image(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        area = self.get_parameter('min_area').value
        mode = self.get_parameter('detection_mode').value
        cable = fixture = None
        if mode == 'black':
            groups = classify_black_shapes(
                image, self.get_parameter('black_max_value').value, area,
                self.get_parameter('cable_min_aspect').value,
                self.get_parameter('fixture_max_aspect').value,
                self.get_parameter('fixture_min_fill').value)
            # Unknown objects also block waypoints: they could be another target.
            if not groups['unknown']:
                cable, fixture = [groups[k][0]['pixel'] if len(groups[k]) == 1 else None
                                  for k in ('cable', 'fixture')]
            for label, items in groups.items():
                for item in items:
                    cv2.drawContours(image, [item['contour']], -1, (0, 180, 255), 2)
                    cv2.putText(image, label + ' candidate', item['pixel'],
                                cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 180, 255), 1)
        else:
            cable = marker(image, [([95,100,60],[135,255,255]), ([20,100,80],[35,255,255])], area)
            fixture = marker(image, [([0,120,80],[10,255,255]), ([170,120,80],[179,255,255])], area)
        self.pixels.publish(String(data=json.dumps(dict(mode=mode, cable=cable, fixture=fixture))))
        for label, point in [('cable', cable), ('fixture', fixture)]:
            if point:
                pixel = tuple(int(v) for v in point)
                cv2.circle(image, pixel, 8, (0,255,0), 2)
                cv2.putText(image, label, pixel, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
        debug = self.bridge.cv2_to_imgmsg(image, 'bgr8'); debug.header = msg.header
        self.debug.publish(debug)
        if self.matrix is None or cable is None or fixture is None:
            return
        if (image.shape[1], image.shape[0]) != self.image_size:
            return
        if any(cv2.pointPolygonTest(self.bounds, point, False) < 0 for point in (cable, fixture)):
            return  # Reject extrapolation outside measured table calibration.
        a, b = project(self.matrix, cable), project(self.matrix, fixture)
        out = WorkspaceWaypoints()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.get_parameter('frame').value
        out.cable_id = 'cable_1'
        out.confidence = 0.5 if mode == 'black' else 1.0  # Heuristic, not a calibrated probability.
        offset = self.get_parameter('fixture_offset').value
        quat = self.get_parameter('tool_quaternion').value
        for pose, xy in [(out.waypoint_1, a), (out.waypoint_2, b + np.array(offset))]:
            pose.position.x, pose.position.y = float(xy[0]), float(xy[1])
            pose.position.z = self.get_parameter('waypoint_z').value
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
        self.pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = PortLocator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
