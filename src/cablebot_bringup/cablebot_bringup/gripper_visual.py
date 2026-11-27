"""RViz view of the gripper fingers opening and closing.

The gripper housing, servo and gear are fixed visuals in the robot model. The two fingers are
published here as mesh markers on /cablebot/gripper in the gripper_base_link frame, slid apart
along the jaw axis by the last COMMANDED opening:

  /gripper_state       jaw_width_m (action interface, mock gripper)   width / open_width
  /gripper/telemetry   commanded_pulse_us (Teensy)                    servo angle between the
                       gripper_controller's close_angle_deg and open_angle_deg

This is a picture of the command, not a measurement: neither source measures the jaws, and a
plug between the fingers is not shown stopping them. Before the first command the fingers are
drawn open. Display only; nothing in the mission or motion code reads this topic.
"""
import math

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from cablebot_interfaces.msg import GripperState, GripperTelemetry

MESH = 'package://cablebot_description/meshes/gripper/%s.stl'
FINGERS = (('left_finger', 1.0), ('right_finger', -1.0))  # mesh, opening direction along x


def quaternion(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll/2), math.sin(roll/2), math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


def clamp(value):
    return min(1.0, max(0.0, value))


def pulse_fraction(pulse, open_deg, close_deg, min_pulse, max_pulse, servo_range_deg):
    """Opening (0 closed .. 1 open) for a commanded servo pulse; None when it cannot be told."""
    if pulse <= 0 or max_pulse <= min_pulse or open_deg == close_deg:
        return None
    angle = (pulse - min_pulse)/(max_pulse - min_pulse)*servo_range_deg
    return clamp((angle - close_deg)/(open_deg - close_deg))


class GripperVisual(Node):
    def __init__(self):
        super().__init__('gripper_visual')
        self.declare_parameter('gripper_config', '')
        self.declare_parameter('frame', 'gripper_base_link')
        self.declare_parameter('open_width', 0.04)       # /gripper_state width drawn fully open
        self.declare_parameter('move_time', 1.0)         # s for the drawn fingers, closed <-> open
        # Teensy pulse <-> servo angle, as in firmware/teensy_gripper/gripper_config.h.
        self.declare_parameter('min_pulse_us', 500)
        self.declare_parameter('max_pulse_us', 2500)
        self.declare_parameter('servo_range_deg', 270.0)
        with open(self.get_parameter('gripper_config').value) as stream:
            cad = yaml.safe_load(stream).get('cad_visual')
        if not cad:
            self.get_logger().info('No cad_visual in the gripper configuration: no finger markers')
            return
        self.xyz, self.rotation = cad['xyz'], quaternion(*cad['rpy'])
        self.travel = float(cad.get('finger_travel', 0.0))
        self.target = self.shown = 1.0
        self.angles = None  # (open_angle_deg, close_angle_deg) of the gripper_controller
        self.period = 0.1
        self.pub = self.create_publisher(MarkerArray, '/cablebot/gripper', 10)
        self.create_subscription(GripperState, '/gripper_state', self.on_state, 10)
        self.create_subscription(GripperTelemetry, '/gripper/telemetry', self.on_telemetry, 10)
        self.parameters = self.create_client(GetParameters, '/gripper_controller/get_parameters')
        self.create_timer(2.0, self.ask_angles)
        self.create_timer(self.period, self.publish)

    def ask_angles(self):
        if not self.parameters.service_is_ready():
            return
        future = self.parameters.call_async(GetParameters.Request(names=['open_angle_deg', 'close_angle_deg']))
        future.add_done_callback(self.on_angles)

    def on_angles(self, future):
        try:
            values = [v.double_value if v.type == 3 else float(v.integer_value) if v.type == 2 else None
                      for v in future.result().values]
        except Exception:  # service went away: keep the last values
            return
        if len(values) == 2 and None not in values:
            self.angles = tuple(values)

    def on_state(self, msg):
        if not msg.fault and math.isfinite(msg.jaw_width_m):
            self.target = clamp(msg.jaw_width_m/float(self.get_parameter('open_width').value))

    def on_telemetry(self, msg):
        if not msg.valid or self.angles is None:
            return
        value = self.get_parameter
        fraction = pulse_fraction(msg.commanded_pulse_us, self.angles[0], self.angles[1],
                                  value('min_pulse_us').value, value('max_pulse_us').value,
                                  value('servo_range_deg').value)
        if fraction is not None:
            self.target = fraction

    def publish(self):
        step = self.period/max(float(self.get_parameter('move_time').value), self.period)
        self.shown += max(-step, min(step, self.target - self.shown))
        out = MarkerArray()
        for index, (name, direction) in enumerate(FINGERS):
            m = Marker(ns='gripper_finger', id=index, type=Marker.MESH_RESOURCE, action=Marker.ADD)
            m.header.frame_id = self.get_parameter('frame').value  # zero stamp: latest TF
            m.frame_locked = True
            m.mesh_resource = MESH % name
            m.pose.position.x = self.xyz[0] + direction*self.travel*self.shown
            m.pose.position.y, m.pose.position.z = float(self.xyz[1]), float(self.xyz[2])
            (m.pose.orientation.x, m.pose.orientation.y,
             m.pose.orientation.z, m.pose.orientation.w) = self.rotation
            m.scale.x = m.scale.y = m.scale.z = 0.001
            m.color.r, m.color.g, m.color.b, m.color.a = 0.95, 0.5, 0.1, 1.0
            out.markers.append(m)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = GripperVisual()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
