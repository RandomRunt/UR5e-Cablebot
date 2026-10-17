"""Mock gripper or Teensy USB-serial JSON protocol. Position is jaw width in metres."""
import json
import os
import select
import termios
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import GripperCommand
from cablebot_interfaces.msg import GripperState

class GripperController(Node):
    def __init__(self):
        super().__init__('gripper_controller')
        for key, value in dict(mode='disabled', serial_device='/dev/ttyACM0', baud_rate=115200,
                               timeout=3.0, max_width=0.05, mock_object_width=0.015).items():
            self.declare_parameter(key, value)
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('disabled', 'mock', 'serial'):
            raise ValueError('mode must be disabled, mock or serial')
        self.lock = threading.Lock()
        self.sequence = 0
        self.fd = None
        self.buffer = b''
        if self.mode == 'serial':
            self.fd = os.open(self.get_parameter('serial_device').value, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            settings = termios.tcgetattr(self.fd)
            settings[0] = settings[1] = settings[3] = 0
            settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            speed = getattr(termios, f'B{self.get_parameter("baud_rate").value}')
            settings[4] = settings[5] = speed
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.pub = self.create_publisher(GripperState, '/gripper_state', 10)
        self.server = ActionServer(self, GripperCommand, '/gripper_command', self.execute,
                                   goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'Gripper mode={self.mode}')

    def goal(self, request):
        width = request.command.position
        effort = request.command.max_effort
        if (self.mode == 'disabled' or not 0 <= width <= self.get_parameter('max_width').value
                or not 0 <= effort < float('inf') or not self.lock.acquire(blocking=False)):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def send(self, value):
        data = (json.dumps(value)+'\n').encode()
        written = os.write(self.fd, data)
        if written != len(data):
            raise RuntimeError('Incomplete serial write')

    def execute(self, handle):
        result = GripperCommand.Result()
        self.sequence += 1
        command_id = self.sequence
        try:
            target = handle.request.command.position
            if self.mode == 'mock':
                object_width = self.get_parameter('mock_object_width').value
                reply = dict(ok=True, width=max(target, object_width), object=target < object_width)
            else:
                self.send(dict(cmd='MOVE', id=command_id, width=target,
                               effort=handle.request.command.max_effort))
                end = time.monotonic() + self.get_parameter('timeout').value
                reply = None
                while time.monotonic() < end and not handle.is_cancel_requested:
                    if select.select([self.fd], [], [], 0.05)[0]:
                        self.buffer += os.read(self.fd, 4096)
                        if len(self.buffer) > 8192:
                            raise RuntimeError('Serial receive buffer overflow')
                        while b'\n' in self.buffer:
                            line, self.buffer = self.buffer.split(b'\n', 1)
                            try:
                                data = json.loads(line)
                            except (ValueError, UnicodeDecodeError):
                                continue
                            if data.get('id') == command_id:
                                reply = data
                    if reply is not None:
                        break
                if handle.is_cancel_requested:
                    self.send(dict(cmd='STOP', id=command_id))
                    handle.canceled()
                    return result
                if reply is None:
                    raise RuntimeError('Teensy response timeout')
            if not reply.get('ok'):
                raise RuntimeError(reply.get('error', 'Teensy reported failure'))
            width = float(reply['width'])
            if not 0 <= width <= self.get_parameter('max_width').value or not isinstance(reply['object'], bool):
                raise RuntimeError('Invalid measured gripper feedback')
            result.position = width
            result.stalled = reply['object']  # Protocol: verified object contact/retention, not motor jam.
            result.reached_goal = abs(width-target) < 0.001
            if not result.stalled and not result.reached_goal:
                raise RuntimeError('Gripper neither reached target nor confirmed object')
            state = GripperState()
            state.header.stamp = self.get_clock().now().to_msg()
            state.jaw_width_m = width
            state.object_detected = result.stalled
            state.detail = 'MOCK feedback' if self.mode == 'mock' else 'Measured Teensy feedback'
            self.pub.publish(state)
            handle.succeed()
        except Exception as ex:
            if self.fd is not None:
                try: self.send(dict(cmd='STOP', id=command_id))
                except OSError: pass
            self.get_logger().error(str(ex))
            state = GripperState(fault=True, detail=str(ex))
            state.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(state)
            handle.abort()
        finally:
            self.lock.release()
        return result

    def destroy_node(self):
        if self.fd is not None:
            os.close(self.fd)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = GripperController()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
