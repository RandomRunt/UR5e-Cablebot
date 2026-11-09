"""FSR serial host + 16-stage mission, with a PTY and synthetic motion/observations.

DDS domain 89. No camera, Teensy, robot, physical grip or insertion is tested.
"""
import json
import os
import select
import signal
import subprocess
import tempfile
import threading
import time
import tty
import unittest

os.environ.update(ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1',
                  ROS_LOG_DIR='/tmp/cablebot-fsr-mission-logs')
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import Trigger
from cablebot_interfaces.action import ExecuteTask
from cablebot_bringup.mock_backend import MockBackend
from cablebot_mission.sequence import STEPS


class ObservedBackend(MockBackend):
    def __init__(self):
        super().__init__()
        self.paths = []
        self.attachments = []
        self.delay = 0.0

    def move(self, request, response):
        self.paths.append(request)
        time.sleep(self.delay)
        return super().move(request, response)

    def payload(self, request, response):
        self.attachments.append(request.data)
        return super().payload(request, response)


class FsrMission(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.master, cls.slave = os.openpty()
        tty.setraw(cls.slave)
        cls.done = threading.Event()
        cls.streaming = threading.Event()
        cls.streaming.set()
        cls.commands = []
        cls.contact = 'detected'
        cls.pending_close = None
        cls.fault = False
        cls.worker = threading.Thread(target=cls.device_loop)
        cls.worker.start()
        cls.logs, cls.processes = [], []
        for package, executable, params in (
            ('cablebot_gripper', 'gripper_controller',
             ['mode:=serial', 'serial_device:=' + os.ttyname(cls.slave),
              'command_enabled:=true', 'require_force_contact:=true',
              'timeout:=1.5', 'telemetry_timeout:=0.3']),
            ('cablebot_mission', 'mission_controller',
             ['gripper_interface:=control', 'pickup_orientation_calibrated:=true',
              'gripper_telemetry_timeout:=0.4', 'operation_timeout:=5.0']),
        ):
            log = tempfile.TemporaryFile(mode='w+')
            cls.logs.append(log)
            args = ['ros2', 'run', package, executable, '--ros-args']
            for value in params:
                args += ['-p', value]
            cls.processes.append(subprocess.Popen(args, stdout=log, stderr=log,
                                                  start_new_session=True))
        rclpy.init()
        cls.node = rclpy.create_node('fsr_mission_test')
        cls.backend = ObservedBackend()
        cls.executor = MultiThreadedExecutor(num_threads=3)
        cls.executor.add_node(cls.node)
        cls.executor.add_node(cls.backend)
        cls.spinner = threading.Thread(target=cls.executor.spin)
        cls.spinner.start()

    @classmethod
    def tearDownClass(cls):
        for proc in cls.processes:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc, log in zip(cls.processes, cls.logs):
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            log.seek(0)
            print(log.read())
            log.close()
        cls.executor.shutdown()
        cls.spinner.join()
        cls.node.destroy_node()
        cls.backend.destroy_node()
        rclpy.shutdown()
        cls.done.set()
        cls.worker.join()
        os.close(cls.master)
        os.close(cls.slave)

    @classmethod
    def device_loop(cls):
        buffer = b''

        def send(packet):
            os.write(cls.master, (json.dumps(packet) + '\n').encode())

        while not cls.done.is_set():
            if cls.streaming.is_set():
                send(dict(event='telemetry', mcu_time_ms=123, sensor_mode_selected=True,
                          fsr_enabled=True, valid=True, fault=cls.fault, force_raw_adc=700,
                          force_voltage_v=0.564, actuator_enabled=cls.pending_close is not None,
                          detail='PTY synthetic FSR', commanded_pulse_us=1500))
            if not select.select([cls.master], [], [], 0.03)[0]:
                continue
            buffer += os.read(cls.master, 4096)
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                command = json.loads(line)
                cls.commands.append(command)
                cmd = command['cmd']
                reply = dict(id=command['id'], ok=True, completed=True)
                if cmd == 'SET_SENSOR_MODE':
                    reply.update(sensor_mode_selected=True, fsr_enabled=command['use_fsr'])
                elif cmd == 'STOP':
                    cls.fault = True
                    if cls.pending_close is not None:
                        send(dict(id=cls.pending_close, ok=False, error='Stopped'))
                        cls.pending_close = None
                elif cmd == 'REARM':
                    cls.fault = False
                elif cmd == 'CLOSE':
                    if cls.contact == 'pending':
                        cls.pending_close = command['id']
                        continue
                    if cls.contact != 'unchecked':
                        reply.update(contact_checked=cls.contact != 'invalid',
                                     force_contact_detected=cls.contact != 'missing')
                    if cls.contact == 'missing':
                        reply.update(ok=False, error='No sustained FSR contact')
                send(reply)

    def until(self, predicate, timeout=8):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            time.sleep(0.01)
        self.assertTrue(predicate(), 'Timed out waiting for test condition')

    def wait(self, future):
        self.until(future.done)
        return future.result()

    def trigger(self, name, asynchronous=False):
        client = self.node.create_client(Trigger, name)
        self.assertTrue(client.wait_for_service(timeout_sec=15), name)
        future = client.call_async(Trigger.Request())
        return future if asynchronous else self.wait(future)

    def strict_contact(self, enabled):
        client = self.node.create_client(SetParameters, '/gripper_controller/set_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=5))
        value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=enabled)
        result = self.wait(client.call_async(SetParameters.Request(parameters=[
            Parameter(name='require_force_contact', value=value)])))
        self.assertTrue(result.results[0].successful)

    def setUp(self):
        type(self).contact = 'detected'
        self.streaming.set()
        self.backend.delay = 0.0
        self.strict_contact(True)
        time.sleep(0.2)
        reset = self.trigger('/mission/reset')
        self.assertTrue(reset.success, reset.message)
        self.backend.paths.clear()
        self.backend.attachments.clear()

    def to_close(self):
        for stage in STEPS[:STEPS.index('close_gripper')]:
            result = self.trigger('/mission/next')
            self.assertTrue(result.success, result.message)
            self.assertIn(stage + ' succeeded', result.message)

    def assert_stopped(self, since):
        self.until(lambda: any(c['cmd'] == 'STOP' for c in self.commands[since:]))
        self.until(lambda: self.backend.stopped)

    def test_full_sixteen_stage_cycle(self):
        for stage in STEPS:
            result = self.trigger('/mission/next')
            self.assertTrue(result.success, result.message)
            self.assertIn(stage + ' succeeded', result.message)
        self.assertIn('complete', self.trigger('/mission/next').message)
        self.assertEqual(len(self.backend.paths), 12)
        self.assertEqual(self.backend.attachments, [True, False])

    def test_missing_unchecked_and_invalid_contact_never_attach(self):
        for mode in ('missing', 'unchecked', 'invalid'):
            with self.subTest(mode=mode):
                self.setUp()
                self.to_close()
                self.strict_contact(False)  # Mission must also enforce evidence independently.
                type(self).contact = mode
                since = len(self.commands)
                result = self.trigger('/mission/next')
                self.assertFalse(result.success)
                if mode == 'unchecked':
                    self.assertIn('required FSR contact', result.message)
                self.assertEqual(self.backend.attachments, [])
                self.assertFalse(self.trigger('/mission/next').success)
                self.assert_stopped(since)

    def test_stale_telemetry_blocks_lift_keeps_payload(self):
        self.to_close()
        self.assertTrue(self.trigger('/mission/next').success)
        count = len(self.backend.paths)
        since = len(self.commands)
        self.streaming.clear()
        time.sleep(0.7)
        result = self.trigger('/mission/next')
        self.assertFalse(result.success)
        self.assertIn('stale', result.message)
        self.assertEqual(len(self.backend.paths), count)
        self.assertEqual(self.backend.attachments, [True])
        self.assert_stopped(since)

    def test_telemetry_loss_during_motion_stops_both(self):
        self.to_close()
        self.assertTrue(self.trigger('/mission/next').success)
        self.backend.delay = 1.0
        count = len(self.backend.paths)
        since = len(self.commands)
        pending = self.trigger('/mission/next', asynchronous=True)
        self.until(lambda: len(self.backend.paths) > count)
        self.streaming.clear()
        result = self.wait(pending)
        self.assertFalse(result.success)
        self.assertIn('stale', result.message)
        self.assertEqual(self.backend.attachments, [True])
        self.assert_stopped(since)

    def test_stop_during_close_never_attaches(self):
        self.to_close()
        type(self).contact = 'pending'
        since = len(self.commands)
        pending = self.trigger('/mission/next', asynchronous=True)
        self.until(lambda: self.pending_close is not None)
        self.assertTrue(self.trigger('/mission/stop').success)
        self.assertFalse(self.wait(pending).success)
        self.assertEqual(self.backend.attachments, [])
        self.assert_stopped(since)

    def test_action_cancel_during_close_never_attaches(self):
        type(self).contact = 'pending'
        since = len(self.commands)
        run = ActionClient(self.node, ExecuteTask, '/execute_task')
        self.assertTrue(run.wait_for_server(timeout_sec=5))
        handle = self.wait(run.send_goal_async(ExecuteTask.Goal()))
        self.assertTrue(handle.accepted)
        self.until(lambda: self.pending_close is not None)
        self.assertTrue(self.wait(handle.cancel_goal_async()).goals_canceling)
        result = self.wait(handle.get_result_async())
        self.assertEqual(result.status, 5)
        self.assertFalse(result.result.success)
        self.assertEqual(self.backend.attachments, [])
        self.assert_stopped(since)


if __name__ == '__main__':
    unittest.main()
