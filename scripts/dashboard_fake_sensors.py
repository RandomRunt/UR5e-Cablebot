#!/usr/bin/python3
"""SYNTHETIC FSR and wrist-force traces for dashboard screenshots. Not measured data.

Loops a 20 s made-up cycle: table contact, grip, lift, insertion press, release.
"""
import math
import random

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from cablebot_interfaces.msg import GripperTelemetry

PERIOD = 20.0


def ramp(t, start, end, low, high):
    """low before start, high after end, smooth in between."""
    if t <= start:
        return low
    if t >= end:
        return high
    s = (t - start) / (end - start)
    return low + (high - low) * (3 * s * s - 2 * s * s * s)


def fsr(t):
    if t < 4.0:
        return 3
    if t < 8.0:
        return ramp(t, 4.0, 5.0, 3, 713)       # close on the plug
    if t < 17.0:
        return ramp(t, 8.0, 9.0, 713, 1062)    # lift
    return ramp(t, 17.0, 17.5, 1062, 3)        # release


def force_z(t):
    rest = -1.2
    if 2.5 <= t < 3.5:
        return ramp(t, 2.5, 3.0, rest, -5.5)   # table contact
    if 3.5 <= t < 4.0:
        return ramp(t, 3.5, 4.0, -5.5, rest)
    if 12.0 <= t < 15.5:
        return ramp(t, 12.0, 15.5, rest, -26.0)  # insertion press
    if 15.5 <= t < 16.5:
        return ramp(t, 15.5, 16.5, -26.0, rest)
    return rest


class FakeSensors(Node):
    def __init__(self):
        super().__init__('fake_sensors')
        self.fsr_pub = self.create_publisher(GripperTelemetry, '/gripper/telemetry', 10)
        self.wrench_pub = self.create_publisher(WrenchStamped, '/force_torque_sensor_broadcaster/wrench', 10)
        self.start = self.get_clock().now()
        self.create_timer(0.05, self.tick)

    def tick(self):
        now = self.get_clock().now()
        t = ((now - self.start).nanoseconds / 1e9) % PERIOD
        raw = max(0, int(fsr(t) + random.gauss(0, 4)))
        telemetry = GripperTelemetry(valid=True, actuator_enabled=True, fsr_enabled=True,
                                     sensor_mode_selected=True, force_raw_adc=raw,
                                     force_voltage_v=raw * 3.3 / 4095,
                                     commanded_pulse_us=1500, detail='SYNTHETIC (screenshot data)')
        telemetry.header.stamp = now.to_msg()
        self.fsr_pub.publish(telemetry)

        wrench = WrenchStamped()
        wrench.header.stamp = now.to_msg()
        wrench.header.frame_id = 'tool0_controller'
        press = -(force_z(t) + 1.2)
        wrench.wrench.force.x = 0.4 + 0.08 * press + 0.3 * math.sin(0.9 * t) + random.gauss(0, 0.15)
        wrench.wrench.force.y = -0.3 - 0.05 * press + 0.3 * math.sin(0.7 * t + 1.0) + random.gauss(0, 0.15)
        wrench.wrench.force.z = force_z(t) + random.gauss(0, 0.15)
        wrench.wrench.torque.x = 0.02 * press + random.gauss(0, 0.01)
        wrench.wrench.torque.y = -0.03 * press + random.gauss(0, 0.01)
        wrench.wrench.torque.z = random.gauss(0, 0.01)
        self.wrench_pub.publish(wrench)


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeSensors())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
