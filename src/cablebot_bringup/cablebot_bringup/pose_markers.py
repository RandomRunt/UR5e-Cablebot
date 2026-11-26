"""RViz markers for live perception: cable connector, grasp, port box and ports.

Subscribes to the existing perception topics and republishes them as one
MarkerArray on /cablebot/markers. Markers keep each message's own frame, so RViz
places them with the same TF the mission uses; if that TF is missing (e.g. the
D435 extrinsic is not yet calibrated) RViz reports it instead of guessing.
Markers expire after `lifetime` seconds so stale detections disappear.
"""
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Pose
from visualization_msgs.msg import Marker, MarkerArray
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, PortDetection

# Approximate plug bodies (x along the plug, tip towards -x), metres.
PLUG = {'usb_a': (0.032, 0.018, 0.009), 'rj45': (0.030, 0.014, 0.012)}
COLOURS = {'usb_a': (0.1, 0.4, 1.0), 'rj45': (1.0, 0.8, 0.1), 'unknown': (0.6, 0.6, 0.6)}


def marker(header, ns, mid, kind, pose, scale, colour, lifetime, text=''):
    m = Marker(header=header, ns=ns, id=mid, type=kind, action=Marker.ADD, pose=pose, text=text)
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = colour
    m.lifetime = lifetime
    return m


def above(pose, dz):
    out = Pose()
    out.position.x, out.position.y, out.position.z = pose.position.x, pose.position.y, pose.position.z + dz
    out.orientation.w = 1.0
    return out


class PoseMarkers(Node):
    def __init__(self):
        super().__init__('pose_markers')
        self.declare_parameter('lifetime', 1.0)
        self.lifetime = Duration(seconds=float(self.get_parameter('lifetime').value)).to_msg()
        self.pub = self.create_publisher(MarkerArray, '/cablebot/markers', 10)
        self.create_subscription(ConnectorDetection, '/cable_pose', self.on_cable, 10)
        self.create_subscription(PortDetection, '/port_pose', self.on_port, 10)
        self.create_subscription(BoxDetection, '/port_box_pose', self.on_box, 10)

    def on_cable(self, msg):
        kind = msg.connector_type if msg.connector_type in PLUG else 'unknown'
        r, g, b = COLOURS[kind]
        size = PLUG.get(kind, (0.03, 0.015, 0.01))
        # One word per line: RViz text rendering is more robust without spaces.
        label = '\n'.join([msg.connector_id or 'cable', '%s_%.0f%%' % (kind, 100*msg.confidence)] +
                          ([] if msg.orientation_resolved else ['orientation?']))
        out = MarkerArray(markers=[
            marker(msg.header, 'connector', 0, Marker.CUBE, msg.connector_pose, size, (r, g, b, 0.9), self.lifetime),
            # Grasp target as an arrow along its x axis plus a small sphere at the TCP point.
            marker(msg.header, 'grasp', 0, Marker.ARROW, msg.grasp_pose, (0.06, 0.006, 0.006),
                   (0.1, 0.9, 0.1, 0.9), self.lifetime),
            marker(msg.header, 'grasp', 1, Marker.SPHERE, msg.grasp_pose, (0.012, 0.012, 0.012),
                   (0.1, 0.9, 0.1, 0.9), self.lifetime),
            marker(msg.header, 'connector_label', 0, Marker.TEXT_VIEW_FACING, above(msg.connector_pose, 0.04),
                   (0.0, 0.0, 0.018), (1.0, 1.0, 1.0, 1.0), self.lifetime, label),
        ])
        self.pub.publish(out)

    def on_port(self, msg):
        kind = msg.connector_type if msg.connector_type in COLOURS else 'unknown'
        r, g, b = COLOURS[kind]
        out = MarkerArray(markers=[
            marker(msg.header, 'port', 0, Marker.ARROW, msg.pose, (0.05, 0.006, 0.006), (r, g, b, 0.9), self.lifetime),
            marker(msg.header, 'port_label', 0, Marker.TEXT_VIEW_FACING, above(msg.pose, 0.0),
                   (0.0, 0.0, 0.018), (1.0, 1.0, 1.0, 1.0), self.lifetime,
                   '%s\n%s_%.0f%%' % (msg.port_id or 'port', kind, 100*msg.confidence)),
        ])
        self.pub.publish(out)

    def on_box(self, msg):
        # The message pose is the top-face centre: draw the block down to the table.
        body = Pose()
        body.position.x, body.position.y = msg.pose.position.x, msg.pose.position.y
        body.position.z = msg.pose.position.z/2
        body.orientation = msg.pose.orientation
        height = max(float(msg.pose.position.z), 0.01)
        # One marker per box: an id from its position on a 10 cm grid, so two boxes in view
        # do not replace each other.
        number = (int(round(msg.pose.position.x*10)) % 100)*100 + int(round(msg.pose.position.y*10)) % 100
        self.pub.publish(MarkerArray(markers=[
            marker(msg.header, 'port_box', number, Marker.CUBE, body, (float(msg.length), float(msg.width), height),
                   (0.1, 0.8, 0.3, 0.45), self.lifetime),
            marker(msg.header, 'port_box_label', number, Marker.TEXT_VIEW_FACING, above(msg.pose, 0.05),
                   (0.0, 0.0, 0.018), (1.0, 1.0, 1.0, 1.0), self.lifetime, 'port_box\n%.0f%%' % (100*msg.confidence)),
        ]))


def main(args=None):
    rclpy.init(args=args)
    node = PoseMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
