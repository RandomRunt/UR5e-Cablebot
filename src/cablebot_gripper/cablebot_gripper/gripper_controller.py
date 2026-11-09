"""FSR bench commands and legacy measured-width action (metres), with explicit mocks."""
import os
import termios
import threading
import time
import math

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import GripperCommand
from cablebot_interfaces.msg import GripperState, GripperTelemetry
from cablebot_interfaces.srv import GripperControl
from std_srvs.srv import Trigger
from rcl_interfaces.msg import ParameterDescriptor
from .serial_transport import SerialTransport

class GripperController(Node):
    def __init__(self):
        super().__init__('gripper_controller')
        for key, value in dict(mode='disabled', serial_device='/dev/ttyACM0', baud_rate=115200,
                               timeout=3.0, max_width=0.05, mock_object_width=0.015,
                               command_enabled=False, telemetry_timeout=1.0,
                               open_angle_deg=180.0, close_angle_deg=0.0,
                               require_force_contact=False, use_fsr=True).items():
            self.declare_parameter(key, value, ParameterDescriptor(
                read_only=key == 'use_fsr',
                description='Serial sensor selection; restart node to change' if key == 'use_fsr' else ''))
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('disabled', 'mock', 'serial'):
            raise ValueError('mode must be disabled, mock or serial')
        if self.get_parameter('timeout').value <= 0 or self.get_parameter('telemetry_timeout').value <= 0:
            raise ValueError('timeout and telemetry_timeout must be positive')
        self.use_fsr = self.get_parameter('use_fsr').value
        if type(self.use_fsr) is not bool:
            raise ValueError('use_fsr must be boolean')
        if self.mode == 'serial' and not self.use_fsr and self.get_parameter('require_force_contact').value:
            raise ValueError('require_force_contact needs use_fsr=true')
        self.sensor_mode_matches = False
        self.lock = threading.Lock()
        self.fd = None
        self.transport = None
        self.last_telemetry = time.monotonic()
        self.telemetry_pub = self.create_publisher(GripperTelemetry, '/gripper/telemetry', 10)
        if self.mode == 'serial':
            self.fd = os.open(self.get_parameter('serial_device').value, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            settings = termios.tcgetattr(self.fd)
            settings[0] = settings[1] = settings[3] = 0
            settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            speed = getattr(termios, f'B{self.get_parameter("baud_rate").value}')
            settings[4] = settings[5] = speed
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
            self.transport = SerialTransport(self.fd, self.on_telemetry)
            try:
                self.transport.select_sensor_mode(self.use_fsr, self.get_parameter('timeout').value)
            except Exception:
                self.best_effort_stop()
                self.transport.close(); os.close(self.fd)
                self.fd = self.transport = None
                raise
        self.pub = self.create_publisher(GripperState, '/gripper_state', 10)
        self.server = ActionServer(self, GripperCommand, '/gripper_command', self.execute,
                                   goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        service_group = ReentrantCallbackGroup()
        self.control_service = self.create_service(GripperControl, '/gripper/control', self.control,
                                                callback_group=service_group)
        self.stop_service = self.create_service(Trigger, '/gripper/stop', self.stop_servo,
                                               callback_group=service_group)
        self.rearm_service = self.create_service(Trigger, '/gripper/rearm', self.rearm_servo,
                                                callback_group=service_group)
        self.telemetry_timer = self.create_timer(0.5, self.telemetry_watchdog)
        self.get_logger().info(f'Gripper mode={self.mode}')

    def goal(self, request):
        width = request.command.position
        effort = request.command.max_effort
        if (self.mode == 'disabled' or (self.mode == 'serial' and not self.sensor_mode_matches)
                or not 0 <= width <= self.get_parameter('max_width').value
                or not 0 <= effort < float('inf') or not self.lock.acquire(blocking=False)):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_telemetry(self, data):
        try:
            msg = GripperTelemetry()
            msg.header.stamp = self.get_clock().now().to_msg()
            for key in ('valid', 'actuator_enabled', 'fault',
                        'sensor_mode_selected', 'fsr_enabled'):
                if not isinstance(data.get(key), bool):
                    return
                setattr(msg, key, data[key])
            for key in ('force_voltage_v',):
                value = data.get(key)
                if msg.valid and (isinstance(value, bool) or not isinstance(value, (float, int))
                                  or not math.isfinite(value)):
                    return
                setattr(msg, key, float(value) if value is not None else float('nan'))
            raw = data.get('force_raw_adc')
            if type(raw) is not int or not 0 <= raw <= 4095:
                return
            if msg.valid and (not msg.fsr_enabled or raw >= 4095 or not 0 <= msg.force_voltage_v <= 3.3):
                return
            msg.force_raw_adc = raw
            pulse = data.get('commanded_pulse_us', 0)
            uptime = data.get('mcu_time_ms', 0)
            if type(pulse) is not int or not 0 <= pulse <= 65535:
                return
            if type(uptime) is not int or not 0 <= uptime <= 4294967295:
                return
            for key in ('contact_checked', 'force_contact_detected'):
                value = data.get(key, False)
                if type(value) is not bool:
                    return
                setattr(msg, key, value)
            contact_id = data.get('contact_command_id', 0)
            if type(contact_id) is not int or not 0 <= contact_id <= 4294967295:
                return
            msg.contact_command_id = contact_id
            if msg.force_contact_detected and (not msg.fsr_enabled or not msg.contact_checked or not msg.valid
                                                 or msg.fault):
                return
            msg.commanded_pulse_us, msg.mcu_time_ms = pulse, uptime
            msg.detail = str(data.get('detail', 'FSR raw ADC telemetry'))
            if msg.sensor_mode_selected and msg.fsr_enabled != self.use_fsr:
                msg.valid = False; msg.fault = True
                msg.contact_checked = msg.force_contact_detected = False
                msg.detail = 'MCU sensor mode differs from configured use_fsr'
            self.sensor_mode_matches = msg.sensor_mode_selected and msg.fsr_enabled == self.use_fsr
            self.last_telemetry = time.monotonic()
            self.telemetry_pub.publish(msg)
        except (TypeError, ValueError, OverflowError):
            return

    def telemetry_watchdog(self):
        if self.transport and time.monotonic() - self.last_telemetry > self.get_parameter('telemetry_timeout').value:
            self.sensor_mode_matches = False
            msg = GripperTelemetry(valid=False, fault=True, detail='FSR telemetry stale or unavailable')
            msg.header.stamp = self.get_clock().now().to_msg()
            for key in ('force_voltage_v',):
                setattr(msg, key, float('nan'))
            self.telemetry_pub.publish(msg)

    def best_effort_stop(self):
        if self.transport:
            try:
                self.transport.stop()
            except (OSError, RuntimeError):
                pass

    def control(self, request, response):
        if not self.transport or not self.get_parameter('command_enabled').value:
            response.reason = 'Serial mode and command_enabled are required'
            return response
        if not self.sensor_mode_matches:
            response.reason = 'MCU sensor mode missing, mismatched or telemetry stale'
            return response
        command = request.command.upper().strip()
        if command not in ('OPEN', 'CLOSE', 'HOME'):
            response.reason = 'Expected OPEN, CLOSE or HOME; use /gripper/stop for STOP'
            return response
        if not self.lock.acquire(blocking=False):
            response.reason = 'Gripper busy'
            return response
        try:
            payload = dict(cmd=command)
            if command in ('OPEN', 'CLOSE'):
                angle = self.get_parameter(command.lower() + '_angle_deg').value
                if isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle) or angle < 0:
                    response.reason = 'Servo angle must be a finite nonnegative number of degrees'
                    return response
                payload['angle_deg'] = float(angle)
            require_contact = command == 'CLOSE' and self.get_parameter('require_force_contact').value
            if require_contact:
                payload['require_contact'] = True
            reply = self.transport.request(payload, self.get_parameter('timeout').value)
            response.success = reply.get('ok') is True and reply.get('completed') is True
            response.reason = str(reply.get('reason' if response.success else 'error',
                                            'Command not completed; ACK alone is insufficient'))
            checked = reply.get('contact_checked', False)
            detected = reply.get('force_contact_detected', False)
            if type(checked) is not bool or type(detected) is not bool or (detected and (not checked or command != 'CLOSE' or not self.use_fsr)):
                response.success = False
                response.reason = 'Invalid MCU force-contact result'
            else:
                response.contact_checked = checked
                response.force_contact_detected = detected
            if require_contact and response.success and not (checked is True and detected is True):
                response.success = False
                response.reason = 'CLOSE completed without required force contact (or legacy firmware)'
            if not response.success:
                self.best_effort_stop()
        except Exception as ex:
            self.best_effort_stop()
            response.reason = str(ex)
        finally:
            self.lock.release()
        return response

    def stop_servo(self, request, response):
        if not self.transport:
            response.message = 'Serial mode required'
            return response
        try:
            self.transport.stop()
            response.success = True
            response.message = 'STOP sent; physical stop and MCU acknowledgement not confirmed'
        except Exception as ex:
            response.message = str(ex)
        return response

    def rearm_servo(self, request, response):
        if not self.transport or not self.lock.acquire(blocking=False):
            response.message = 'Serial mode required or gripper busy'
            return response
        try:
            reply = self.transport.request(dict(cmd='REARM'), self.get_parameter('timeout').value)
            response.success = reply.get('ok') is True
            response.message = str(reply.get('reason' if response.success else 'error', 'MCU rearmed'))
        except Exception as ex:
            response.message = str(ex)
        finally:
            self.lock.release()
        return response

    def execute(self, handle):
        result = GripperCommand.Result()
        try:
            target = handle.request.command.position
            if self.mode == 'mock':
                object_width = self.get_parameter('mock_object_width').value
                reply = dict(ok=True, width=max(target, object_width), object=target < object_width)
            else:
                try:
                    reply = self.transport.request(dict(cmd='MOVE', width=target,
                        effort=handle.request.command.max_effort), self.get_parameter('timeout').value,
                        canceled=lambda: handle.is_cancel_requested)
                except InterruptedError:
                    self.best_effort_stop()
                    handle.canceled()
                    return result
            if reply.get('ok') is not True:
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
            self.best_effort_stop()
            self.get_logger().error(str(ex))
            state = GripperState(fault=True, detail=str(ex))
            state.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(state)
            handle.abort()
        finally:
            self.lock.release()
        return result

    def destroy_node(self):
        if self.transport:
            self.best_effort_stop()
            self.transport.close()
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
