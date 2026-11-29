"""Real-time D435 scene perception, published in the robot base frame.

Every processed frame gives: /port_box_pose (box top), /port_pose (each visible port),
/cable_pose (each cable, nearest the base first), /depth/debug_image, and live outlines
on /cablebot/markers for RViz. The camera pose comes from TF at each image's timestamp,
so it works from the home scan and while the eye-in-hand camera moves.

detector: yolo uses the YOLO node's detections (/yolo/cable_pose, /yolo/port_pose, camera
optical frame) for cable and port type and position. This node then adds what YOLO does not
give: base_link coordinates, the box (from depth, or from two ports), port height and
orientation from the box top, and the plug direction from the matching geometric cable.
"""
from collections import deque
import math

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, PortDetection
from .scene_detection import Settings, detect_scene, local_plug_direction, rect_corners, to_local


def yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2))


def port_quaternion(wide_yaw):
    """Port frame: +z straight down into the port, +y along the opening's wide side."""
    # Rz(wide_yaw - 90 deg) followed by a half turn about the local x axis.
    half = (wide_yaw + math.pi/2)/2
    # q = Rz(a) * Rx(pi), with Rz(a) taking local y to the wide axis after the flip.
    return (math.cos(half), math.sin(half), 0.0, 0.0)


def rotation_matrix(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]], np.float32)


class CablePoseEstimator(Node):
    def __init__(self):
        super().__init__('cable_pose_estimator')
        defaults = dict(rgb_topic='/camera/camera/color/image_raw',
                        depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                        camera_info_topic='/camera/camera/color/camera_info',
                        frame='base_link', max_rate=10.0, tf_timeout=0.5, table_z=0.0,
                        min_depth=0.15, max_depth=1.5, box_length=0.20, box_width=0.08, box_top=0.12,
                        black_max_value=65, black_table_ratio=0.5, plug_tip_offset=0.028, default_connector_type='',
                        detector='geometric', yolo_cable_topic='/yolo/cable_pose', yolo_port_topic='/yolo/port_pose',
                        yolo_max_age=1.0, yolo_match_distance=0.03, depth_box=True,
                        # YOLO mode: when YOLO reports no cable for yolo_max_age, publish the
                        # geometric cable instead (found from the dark wire; plug at its wider or
                        # labelled end). Type: the YOLO type last seen there, else default_connector_type.
                        geometric_cable_fallback=True)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        get = lambda name: self.get_parameter(name).value
        self.frame = get('frame')
        self.settings = Settings(table_z=float(get('table_z')), min_depth=float(get('min_depth')),
                                 max_depth=float(get('max_depth')), box_size=(float(get('box_length')), float(get('box_width'))),
                                 box_top=float(get('box_top')), dark_value=int(get('black_max_value')), dark_table_ratio=float(get('black_table_ratio')),
                                 plug_tip_offset=float(get('plug_tip_offset')),
                                 default_connector_type=get('default_connector_type'))
        self.yolo = get('detector') == 'yolo'
        if get('detector') not in ('geometric', 'yolo'):
            raise ValueError('detector must be geometric or yolo')
        if self.yolo:
            # Cable type comes from YOLO; the geometry only supplies the plug direction.
            self.settings.default_connector_type = 'unknown'
        self.min_period = 1.0/float(get('max_rate'))
        self.last_processed = 0.0
        self.pending = None
        self.warned_tf = False
        self.bridge = CvBridge()
        self.info = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, get('camera_info_topic'), self.on_info, qos_profile_sensor_data)
        self.rgb = message_filters.Subscriber(self, Image, get('rgb_topic'), qos_profile=qos_profile_sensor_data)
        self.depth = message_filters.Subscriber(self, Image, get('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.rgb, self.depth], 10, 0.05)
        self.sync.registerCallback(self.on_frames)
        self.pub = self.create_publisher(ConnectorDetection, '/cable_pose', 10)
        self.box_pub = self.create_publisher(BoxDetection, '/port_box_pose', 10)
        self.port_pub = self.create_publisher(PortDetection, '/port_pose', 10)
        self.debug = self.create_publisher(Image, '/depth/debug_image', 10)
        self.markers = self.create_publisher(MarkerArray, '/cablebot/markers', 10)
        # Live TF frames for what the D435 sees now (RViz fades them when detection stops).
        self.broadcaster = TransformBroadcaster(self)
        self.create_timer(0.02, self.process_pending)
        self.counts = dict(frames=0, box=0, cables=0, ports=0, yolo_in=0, yolo_tf_dropped=0,
                           with_direction=0, direction_fallback=0, geometric_cables=0)
        self.last_yolo_cable = -1e9
        self.yolo_cable_types = deque(maxlen=50)   # (time, (x, y), type) of recent YOLO cables
        self.create_timer(5.0, self.report)
        self.yolo_queue = deque(maxlen=100)
        self.last_scene = None   # (time s, scene) from the geometric detection
        self.recent_ports = {}   # type -> (time s, msg in base_link)
        if self.yolo:
            self.create_subscription(ConnectorDetection, get('yolo_cable_topic'), self.on_yolo, 20)
            self.create_subscription(PortDetection, get('yolo_port_topic'), self.on_yolo, 20)
            self.get_logger().info('detector=yolo: cable and port type/position from %s and %s'
                                   % (get('yolo_cable_topic'), get('yolo_port_topic')))

    def on_info(self, msg):
        self.info = msg

    def on_frames(self, rgb, depth):
        # Newest frames only: the timer processes them once TF at their time has arrived.
        self.pending = (rgb, depth)

    def on_yolo(self, msg):
        self.counts['yolo_in'] += 1
        self.yolo_queue.append(msg)

    def report(self):
        """One line every 5 s: what was detected and published (or why not)."""
        c = self.counts
        text = 'last 5 s: %d frames processed; published box %d, cables %d, ports %d' % (
            c['frames'], c['box'], c['cables'], c['ports'])
        if self.yolo:
            text += ('; YOLO detections in %d, dropped for missing camera TF %d; cables with plug direction %d '
                     '(%d from the local fallback); geometric cables used (YOLO saw none) %d'
                     % (c['yolo_in'], c['yolo_tf_dropped'], c['with_direction'], c['direction_fallback'],
                        c['geometric_cables']))
        if c['frames'] == 0:
            text += ' (no synchronised colour+depth frames with camera TF: check the D435 and TF)'
        self.get_logger().info(text)
        self.counts = {key: 0 for key in c}

    def process_pending(self):
        if self.yolo:
            self.process_yolo()
        if self.pending is None or self.info is None:
            return
        now = self.get_clock().now().nanoseconds*1e-9
        if now - self.last_processed < self.min_period:
            return
        rgb, depth = self.pending
        stamp = Time.from_msg(rgb.header.stamp)
        try:
            transform = self.tf.lookup_transform(self.frame, rgb.header.frame_id, stamp)
        except Exception as ex:
            if now - stamp.nanoseconds*1e-9 > float(self.get_parameter('tf_timeout').value):
                self.pending = None
                if not self.warned_tf:
                    self.get_logger().warning(f'No camera TF to {self.frame}: {ex}')
                    self.warned_tf = True
            return
        self.pending = None
        image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        values = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding == '16UC1':
            values = values.astype(np.float32)*0.001
        elif depth.encoding != '32FC1':
            return
        if image.shape[:2] != values.shape or self.info.width != image.shape[1] or self.info.height != image.shape[0]:
            return
        # Aligned depth must use the colour optical frame/intrinsics.
        if self.info.header.frame_id != rgb.header.frame_id or depth.header.frame_id != rgb.header.frame_id:
            return
        self.last_processed = now
        self.counts['frames'] += 1
        r, t = transform.transform.rotation, transform.transform.translation
        k = self.info.k
        scene = detect_scene(image, values, (k[0], k[4], k[2], k[5]), rotation_matrix((r.x, r.y, r.z, r.w)),
                             np.array((t.x, t.y, t.z), np.float32), self.settings)
        if self.yolo and not self.get_parameter('depth_box').value:
            scene['box'], scene['boxes'] = None, []  # box from the two YOLO ports only
        self.publish_scene(scene, rgb.header.stamp)
        self.publish_debug(image, scene, rgb.header)

    def publish_frame(self, name, stamp, pose):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.frame, name
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            pose.position.x, pose.position.y, pose.position.z
        t.transform.rotation = pose.orientation
        self.broadcaster.sendTransform(t)

    def now_s(self):
        return self.get_clock().now().nanoseconds*1e-9

    def process_yolo(self):
        """Publish each YOLO detection in base_link once TF at its image time is available."""
        timeout = float(self.get_parameter('tf_timeout').value)
        waiting = deque()
        while self.yolo_queue:
            msg = self.yolo_queue.popleft()
            stamp = Time.from_msg(msg.header.stamp)
            try:
                t = self.tf.lookup_transform(self.frame, msg.header.frame_id, stamp)
            except Exception:
                if self.now_s() - stamp.nanoseconds*1e-9 <= timeout:
                    waiting.append(msg)
                else:
                    self.counts['yolo_tf_dropped'] += 1
                continue
            r, p = t.transform.rotation, t.transform.translation
            local = msg.grasp_pose.position if isinstance(msg, ConnectorDetection) else msg.pose.position
            xyz = rotation_matrix((r.x, r.y, r.z, r.w)) @ np.array((local.x, local.y, local.z), np.float32)
            xyz = xyz + np.array((p.x, p.y, p.z), np.float32)
            if isinstance(msg, ConnectorDetection):
                self.publish_yolo_cable(msg, xyz)
            else:
                self.publish_yolo_port(msg, xyz)
        self.yolo_queue.extend(waiting)

    def recent_scene(self):
        if self.last_scene and self.now_s() - self.last_scene[0] <= float(self.get_parameter('yolo_max_age').value):
            return self.last_scene[1]
        return None

    def current_box(self, xy=None):
        """The depth-detected box under a point (any of several boxes; None if the point is on
        none), or without depth boxes one estimated from the two port types seen together."""
        scene = self.recent_scene()
        memory = getattr(self, 'box_memory', [])
        if scene is not None and scene.get('boxes'):
            for box in scene['boxes']:
                if xy is not None:
                    lx, ly = to_local(np.array((xy[0], xy[1])), box['center'], box['yaw'])
                    if abs(lx) > box['size'][0]/2 + 0.03 or abs(ly) > box['size'][1]/2 + 0.03:
                        continue
                found = dict(center=tuple(box['center']), yaw=box['yaw'], top=box['top'], size=box['size'],
                             confidence=box['confidence'])
                # Remember it: with the camera straight above one port the box is partly out of
                # view and not detected, but it has not moved.
                memory = [(t, m) for t, m in memory if math.dist(m['center'], found['center']) > 0.05]
                self.box_memory = memory + [(self.now_s(), found)]
                return found
        if xy is not None:
            for t, box in reversed(memory):
                if self.now_s() - t > 20.0:
                    continue
                lx, ly = to_local(np.array((xy[0], xy[1])), box['center'], box['yaw'])
                if abs(lx) <= box['size'][0]/2 + 0.03 and abs(ly) <= box['size'][1]/2 + 0.03:
                    return box
        if scene is not None and scene.get('boxes'):
            return None
        age = float(self.get_parameter('yolo_max_age').value)
        ports = [xyz for t, xyz in self.recent_ports.values() if self.now_s() - t <= age]
        if len(ports) < 2:
            return None
        a, b = ports[0], ports[1]
        return dict(center=((a[0] + b[0])/2, (a[1] + b[1])/2), yaw=math.atan2(b[1] - a[1], b[0] - a[0]),
                    top=(a[2] + b[2])/2, size=self.settings.box_size, confidence=0.5)

    def publish_yolo_port(self, msg, xyz):
        if msg.connector_type not in ('usb_a', 'rj45'):
            return
        self.recent_ports[msg.connector_type] = (self.now_s(), (float(xyz[0]), float(xyz[1]), float(xyz[2])))
        box = self.current_box((float(xyz[0]), float(xyz[1])))
        if box is None:
            return   # no box, or the port is not on any detected box
        scene = self.recent_scene()
        if scene is None or scene['box'] is None:
            self.publish_box(box, msg.header.stamp)
        lx, ly = to_local(np.array((xyz[0], xyz[1])), box['center'], box['yaw'])
        if abs(lx) > box['size'][0]/2 + 0.03 or abs(ly) > box['size'][1]/2 + 0.03:
            return  # not on the box top
        out = PortDetection(port_id=msg.port_id, connector_type=msg.connector_type, confidence=float(msg.confidence))
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.frame
        # The opening is on the box top; its wide side runs along the box (as modelled).
        out.pose.position.x, out.pose.position.y, out.pose.position.z = float(xyz[0]), float(xyz[1]), float(box['top'])
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = port_quaternion(box['yaw'])
        self.port_pub.publish(out)
        self.publish_frame('detected_port_' + out.connector_type, out.header.stamp, out.pose)
        self.counts['ports'] += 1

    def publish_yolo_cable(self, msg, xyz):
        if msg.connector_type not in ('usb_a', 'rj45'):
            return
        out = ConnectorDetection(connector_id=msg.connector_id, connector_type=msg.connector_type,
                                 confidence=float(msg.confidence), orientation_resolved=False)
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.frame
        grasp, z, yaw = (float(xyz[0]), float(xyz[1])), self.settings.table_z + self.settings.plug_center_height, 0.0
        direction = self.plug_direction(np.array(grasp))
        if direction is not None:
            yaw, z = direction
            out.orientation_resolved = True
            self.counts['with_direction'] += 1
        for pose in (out.connector_pose, out.grasp_pose):
            pose.position.x, pose.position.y, pose.position.z = grasp[0], grasp[1], z
            o = pose.orientation
            o.x, o.y, o.z, o.w = yaw_quaternion(yaw)
        self.pub.publish(out)
        self.publish_frame('detected_cable', out.header.stamp, out.grasp_pose)
        self.counts['cables'] += 1
        self.last_yolo_cable = self.now_s()
        self.yolo_cable_types.append((self.last_yolo_cable, grasp, msg.connector_type))

    def plug_direction(self, plug):
        """Plug direction at a YOLO plug position, from the geometric cable outline passing it.

        Uses the outline near the plug, not the geometric tip, so it works whichever end the
        geometric detector took as the plug. Points away from the rest of the cable.
        Returns (yaw, z) or None.
        """
        scene = self.recent_scene()
        if scene is None:
            return None
        limit = float(self.get_parameter('yolo_match_distance').value)
        best = None
        for cable in scene['cables']:
            points = np.asarray(cable['outline'], float)
            if len(points) < 3:
                continue
            gap = float(np.min(np.linalg.norm(points - plug, axis=1)))
            if gap <= limit and (best is None or gap < best[0]):
                best = (gap, points, cable)
        if best is None:
            # No accepted geometric cable at the plug (cut by the image edge, odd shape, a dark
            # mark nearby...): use the cable-coloured pixels around the plug itself.
            yaw = local_plug_direction(scene.get('dark', ()), plug, self.settings.tip_axis_window)
            if yaw is None:
                return None
            self.counts['direction_fallback'] += 1
            return yaw, self.settings.table_z + self.settings.plug_center_height
        _, points, cable = best
        local = points[np.linalg.norm(points - plug, axis=1) < self.settings.tip_axis_window]
        if len(local) < 3:
            return None
        _, _, vt = np.linalg.svd(local - local.mean(axis=0), full_matrices=False)
        axis = vt[0]
        # The cable body lies behind the plug: point the axis away from it.
        if np.dot(points.mean(axis=0) - plug, axis) > 0:
            axis = -axis
        return float(math.atan2(axis[1], axis[0])), float(cable['z'])

    def publish_box(self, box, stamp, index=0):
        """index 0 = the box nearest the robot base; others get numbered TF frames."""
        msg = BoxDetection(confidence=float(box['confidence']))
        msg.header.stamp, msg.header.frame_id = stamp, self.frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = *box['center'], box['top']
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = yaw_quaternion(box['yaw'])
        msg.length, msg.width = float(box['size'][0]), float(box['size'][1])
        self.box_pub.publish(msg)
        self.publish_frame('detected_port_box' if index == 0 else 'detected_port_box_%d' % (index + 1),
                           stamp, msg.pose)
        self.counts['box'] += 1

    def publish_scene(self, scene, stamp):
        self.last_scene = (self.now_s(), scene)
        markers = MarkerArray()
        for number, box in enumerate(scene.get('boxes') or ([scene['box']] if scene['box'] is not None else [])):
            self.publish_box(box, stamp, number)
        for index, port in enumerate([] if self.yolo else scene['ports']):
            msg = PortDetection(port_id='%s_%d' % (port['type'], index), connector_type=port['type'],
                                confidence=float(port['confidence']))
            msg.header.stamp, msg.header.frame_id = stamp, self.frame
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = *port['center'], port['top']
            o = msg.pose.orientation
            o.x, o.y, o.z, o.w = port_quaternion(port['yaw'])
            self.port_pub.publish(msg)
            self.publish_frame('detected_port_' + port['type'], stamp, msg.pose)
            self.counts['ports'] += 1
        for index, cable in enumerate(scene['cables']):
            msg = ConnectorDetection(connector_id='cable_%d' % (index + 1), connector_type=cable['type'],
                                     confidence=float(cable['confidence']), orientation_resolved=True)
            msg.header.stamp, msg.header.frame_id = stamp, self.frame
            for pose in (msg.connector_pose, msg.grasp_pose):
                pose.position.x, pose.position.y, pose.position.z = float(cable['grasp'][0]), float(cable['grasp'][1]), float(cable['z'])
                o = pose.orientation
                o.x, o.y, o.z, o.w = yaw_quaternion(cable['yaw'])
            # YOLO mode: a cable whose plug YOLO has not reported lately (no connector head found)
            # is still published from the geometry, so it can be chosen on the dashboard map.
            # "Lately" = within 2 s anywhere along this cable's outline.
            fallback = False
            if self.yolo and self.get_parameter('geometric_cable_fallback').value:
                window = max(2.0, float(self.get_parameter('yolo_max_age').value))
                outline_xy = np.asarray(cable['outline'], dtype=float)[:, :2]
                fallback = not any(
                    self.now_s() - t <= window
                    and float(np.min(np.linalg.norm(outline_xy - np.array(xy), axis=1))) <= 0.05
                    for t, xy, kind in self.yolo_cable_types)
            if fallback:
                # The type YOLO last gave near here (10 s), else 'unknown' (the mission only takes
                # an unknown cable when the operator chose it together with a port).
                recent = [kind for t, xy, kind in self.yolo_cable_types
                          if self.now_s() - t < 10.0 and math.dist(xy, cable['grasp']) < 0.05]
                if recent:
                    msg.connector_type = recent[-1]
                self.counts['geometric_cables'] += 1
            if not self.yolo or fallback:
                self.pub.publish(msg)
                if index == 0:
                    self.publish_frame('detected_cable', stamp, msg.grasp_pose)
                self.counts['cables'] += 1
            points = cable['outline']
            order = np.argsort(np.linalg.norm(points - cable['tip'], axis=1))
            outline = Marker(ns='cable_outline', id=index, type=Marker.SPHERE_LIST, action=Marker.ADD)
            outline.header.stamp, outline.header.frame_id = stamp, self.frame
            outline.pose.orientation.w = 1.0
            outline.scale.x = outline.scale.y = outline.scale.z = 0.006
            outline.color.r, outline.color.g, outline.color.b, outline.color.a = 1.0, 0.2, 0.8, 0.9
            outline.lifetime = Duration(seconds=0.5).to_msg()
            outline.points = [Point(x=float(p[0]), y=float(p[1]), z=float(cable['z'])) for p in points[order]]
            markers.markers.append(outline)
        if markers.markers:
            self.markers.publish(markers)

    def publish_debug(self, image, scene, header):
        for item in scene.get('boxes') or ([scene['box']] if scene['box'] is not None else []):
            image[item['mask']] = image[item['mask']]//2 + np.array((0, 200, 0), np.uint8)//2
        for cable in scene['cables']:
            image[cable['mask']] = (200, 0, 200)
        y = 20
        found = scene.get('boxes') or ([scene['box']] if scene['box'] is not None else [])
        lines = ['box %s' % (', '.join('%.0f%%' % (100*b['confidence']) for b in found) or 'not found'),
                 'ports: ' + (', '.join(p['type'] for p in scene['ports']) or 'none'),
                 'cables: ' + (', '.join(c['type'] for c in scene['cables']) or 'none')]
        for line in lines:
            cv2.putText(image, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
            y += 20
        debug = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        debug.header = header
        self.debug.publish(debug)


def main(args=None):
    rclpy.init(args=args)
    node = CablePoseEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
