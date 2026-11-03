"""One cable: observe, approach, grip, lift, transfer. No insertion or release."""
import copy
import json
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from tf2_ros import Buffer, TransformListener
from cablebot_interfaces.action import ExecuteTask
from cablebot_interfaces.msg import WorkspaceWaypoints, ConnectorDetection, GripperTelemetry
from cablebot_interfaces.srv import GripperControl, MoveToPose
from .sequence import Sequence

# Stages that command the gripper or rely on it being healthy.
GRIPPER_STAGES = ('open_gripper', 'approach', 'close_gripper', 'lift', 'move_fixture')

class MissionController(Node):
    def __init__(self):
        super().__init__('mission_controller')
        defaults = dict(frame='base_link', observation_timeout=5.0, operation_timeout=45.0,
                        max_observation_age=2.0, min_confidence=0.5,
                        open_width=0.032, closed_width=0.0, grip_effort=10.0,
                        pregrasp_height=0.06, tcp_z_offset=0.0,
                        tool_quaternion=[1.0, 0.0, 0.0, 0.0],
                        pickup_orientation_calibrated=False,
                        gripper_interface='action', gripper_telemetry_timeout=2.0)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        if self.param('gripper_interface') not in ('action', 'service'):
            raise ValueError('gripper_interface must be action or service')
        self.group = ReentrantCallbackGroup()
        self.sequence = Sequence()
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.workspace = None
        self.connector = None
        self.workspace_goal = None
        self.grasp = None
        self.depth_after_ns = 0
        self.active_grip = None
        self.stop_future = None
        self.gripper_telemetry = None
        self.gripper_telemetry_time = 0.0
        self.status_pub = self.create_publisher(String, '/task_status', 10)
        self.create_subscription(WorkspaceWaypoints, '/workspace_waypoints',
                                 lambda msg: setattr(self, 'workspace', msg), 10,
                                 callback_group=self.group)
        self.create_subscription(ConnectorDetection, '/cable_pose',
                                 lambda msg: setattr(self, 'connector', msg), 10,
                                 callback_group=self.group)
        self.move = self.create_client(MoveToPose, '/motion/move', callback_group=self.group)
        self.stop = self.create_client(Trigger, '/motion/stop', callback_group=self.group)
        self.rearm = self.create_client(Trigger, '/motion/rearm', callback_group=self.group)
        self.payload = self.create_client(SetBool, '/motion/held_connector', callback_group=self.group)
        self.gripper = ActionClient(self, GripperCommand, '/gripper_command', callback_group=self.group)
        self.gripper_control = self.create_client(GripperControl, '/gripper/control',
                                                  callback_group=self.group)
        self.gripper_stop = self.create_client(Trigger, '/gripper/stop', callback_group=self.group)
        self.gripper_rearm = self.create_client(Trigger, '/gripper/rearm', callback_group=self.group)
        self.create_subscription(GripperTelemetry, '/gripper/telemetry', self.on_gripper_telemetry,
                                 10, callback_group=self.group)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_service(Trigger, '/mission/next', self.next, callback_group=self.group)
        self.create_service(Trigger, '/mission/reset', self.reset, callback_group=self.group)
        self.create_service(Trigger, '/mission/stop', self.stop_mission, callback_group=self.group)
        self.server = ActionServer(self, ExecuteTask, '/execute_task', self.execute,
                                   goal_callback=self.goal, cancel_callback=self.cancel_goal,
                                   callback_group=self.group)
        self.status_timer = self.create_timer(1.0, self.publish_status, callback_group=self.group)
        self.publish_status()

    def param(self, key):
        return self.get_parameter(key).value

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps(dict(
            next=self.sequence.next_step, failed=self.sequence.failed,
            busy=self.lock.locked(), stopped=self.cancel.is_set()))))

    def wait(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            if self.cancel.is_set():
                raise RuntimeError('Stopped; reset and inspect physical state before retry')
            if time.monotonic() > end:
                raise RuntimeError('Operation timed out; outcome is unknown')
            time.sleep(0.02)
        if not future.done():
            raise RuntimeError('ROS shutdown')
        result = future.result()
        if result is None:
            raise RuntimeError('Endpoint returned no result')
        return result

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f'Service unavailable: {client.srv_name}')
        result = self.wait(client.call_async(request), self.param('operation_timeout'))
        if not result.success:
            raise RuntimeError(result.reason if hasattr(result, 'reason') else result.message)
        return result

    def fresh(self, msg, after_ns=0):
        if msg is None:
            return False
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        return (stamp > after_ns and 0 <= age <= self.param('max_observation_age')
                and msg.confidence >= self.param('min_confidence'))

    def observe(self, attr, after_ns=0):
        end = time.monotonic() + self.param('observation_timeout')
        while time.monotonic() < end and not self.cancel.is_set():
            msg = getattr(self, attr)
            if self.fresh(msg, after_ns):
                return copy.deepcopy(msg)
            time.sleep(0.02)
        raise RuntimeError(f'No fresh, confident {attr} observation')

    def move_to(self, pose, cartesian=False):
        request = MoveToPose.Request(target=pose, cartesian=cartesian, execute=True)
        self.call(self.move, request)

    def grip(self, width, require_object=False):
        if not self.gripper.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('Gripper action unavailable')
        goal = GripperCommand.Goal()
        goal.command.position = width
        goal.command.max_effort = self.param('grip_effort')
        pending = self.gripper.send_goal_async(goal)
        def cancel_late_goal(future):
            handle = future.result()
            if self.cancel.is_set() and handle is not None and handle.accepted:
                handle.cancel_goal_async()
        pending.add_done_callback(cancel_late_goal)
        handle = self.wait(pending, self.param('operation_timeout'))
        if not handle.accepted:
            raise RuntimeError('Gripper rejected goal')
        self.active_grip = handle
        try:
            result = self.wait(handle.get_result_async(), self.param('operation_timeout'))
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError('Gripper failed')
            if require_object and not result.result.stalled:
                raise RuntimeError('No measured object contact; retaining grip not confirmed')
            if not require_object and not result.result.reached_goal:
                raise RuntimeError('Gripper did not reach open position')
        except Exception:
            handle.cancel_goal_async()
            raise
        finally:
            # Cancel a potentially still-running grip when the operation is interrupted.
            if self.cancel.is_set():
                handle.cancel_goal_async()
            self.active_grip = None

    def on_gripper_telemetry(self, msg):
        self.gripper_telemetry = msg
        self.gripper_telemetry_time = time.monotonic()

    def service_mode(self):
        return self.param('gripper_interface') == 'service'

    def check_gripper(self):
        age = time.monotonic() - self.gripper_telemetry_time
        if self.gripper_telemetry is None or age > self.param('gripper_telemetry_timeout'):
            raise RuntimeError('Gripper telemetry missing or stale')
        if self.gripper_telemetry.fault:
            raise RuntimeError('Gripper fault: ' + self.gripper_telemetry.detail)

    def command_gripper(self, command):
        self.call(self.gripper_control, GripperControl.Request(command=command))

    def grasp_in_base(self, msg):
        # Full translation transform; pickup orientation is a calibrated fixed policy.
        pose = PoseStamped(header=copy.deepcopy(msg.header), pose=copy.deepcopy(msg.grasp_pose))
        base = self.param('frame')
        if pose.header.frame_id != base:
            tf = self.tf.lookup_transform(base, pose.header.frame_id,
                                          rclpy.time.Time.from_msg(msg.header.stamp))
            q = tf.transform.rotation
            norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if not math.isfinite(norm) or abs(norm-1.0) > 0.01:
                raise RuntimeError('Camera TF rotation is invalid')
            v = pose.pose.position
            # Rotate vector using q*v*q^-1 without another geometry dependency.
            a = (q.x, q.y, q.z)
            b = (v.x, v.y, v.z)
            cross = lambda x, y: (x[1]*y[2]-x[2]*y[1], x[2]*y[0]-x[0]*y[2], x[0]*y[1]-x[1]*y[0])
            c = cross(a, b)
            d = cross(a, c)
            t = tf.transform.translation
            xyz = [b[i] + 2*q.w*c[i] + 2*d[i] for i in range(3)]
            v.x, v.y, v.z = xyz[0]+t.x, xyz[1]+t.y, xyz[2]+t.z
        pose.header.frame_id = base
        pose.pose.position.z += self.param('tcp_z_offset')
        values = self.param('tool_quaternion')
        norm = math.sqrt(sum(v*v for v in values))
        if norm < 1e-6:
            raise RuntimeError('Invalid tool quaternion')
        q = pose.pose.orientation
        q.x, q.y, q.z, q.w = [v/norm for v in values]
        return pose

    def perform(self):
        stage = self.sequence.next_step
        if self.sequence.failed or self.cancel.is_set():
            raise RuntimeError('Mission stopped/failed; inspect state, then reset')
        if stage == 'complete':
            return 'complete: at fixture waypoint; connector hold is not monitored'
        if self.service_mode() and stage in GRIPPER_STAGES:
            self.check_gripper()
        if stage == 'observe_workspace':
            self.workspace_goal = self.observe('workspace')
            if self.workspace_goal.header.frame_id != self.param('frame'):
                raise RuntimeError('Workspace waypoints must already be in mission frame')
        elif stage == 'move_cable':
            self.move_to(PoseStamped(header=self.workspace_goal.header,
                                    pose=self.workspace_goal.waypoint_1))
            self.depth_after_ns = self.get_clock().now().nanoseconds
        elif stage == 'observe_depth':
            msg = self.observe('connector', self.depth_after_ns)
            if msg.connector_type not in ('usb_a', 'rj45'):
                raise RuntimeError('Unsupported connector type')
            if msg.connector_id != self.workspace_goal.cable_id:
                raise RuntimeError('Depth connector ID differs from selected workspace cable')
            self.grasp = self.grasp_in_base(msg)
            self.get_logger().info(f'Detected {msg.connector_type}')
        elif stage == 'open_gripper':
            if self.service_mode():
                self.command_gripper('OPEN')
            else:
                self.grip(self.param('open_width'))
        elif stage == 'approach':
            if not self.param('pickup_orientation_calibrated'):
                raise RuntimeError('Set pickup_orientation_calibrated after validating TCP/orientation')
            pre = copy.deepcopy(self.grasp)
            pre.pose.position.z += self.param('pregrasp_height')
            self.move_to(pre)
            self.move_to(self.grasp, cartesian=True)
        elif stage == 'close_gripper':
            if self.service_mode():
                self.command_gripper('CLOSE')
                self.get_logger().warning('Open-loop CLOSE: cable grip is not verified')
            else:
                self.grip(self.param('closed_width'), require_object=True)
            self.call(self.payload, SetBool.Request(data=True))
        elif stage == 'lift':
            lift = copy.deepcopy(self.grasp)
            lift.pose.position.z += self.param('pregrasp_height')
            self.move_to(lift, cartesian=True)
            self.move_to(PoseStamped(header=self.workspace_goal.header,
                                    pose=self.workspace_goal.waypoint_1))
        elif stage == 'move_fixture':
            self.move_to(PoseStamped(header=self.workspace_goal.header,
                                    pose=self.workspace_goal.waypoint_2))
        self.sequence.advance()
        self.publish_status()
        return f'{stage} succeeded; next={self.sequence.next_step}'

    def stop_pending(self):
        if not rclpy.ok():
            return
        if self.stop.service_is_ready():
            self.stop_future = self.stop.call_async(Trigger.Request())
        if self.service_mode() and self.gripper_stop.service_is_ready():
            self.gripper_stop.call_async(Trigger.Request())
        if self.active_grip is not None:
            self.active_grip.cancel_goal_async()

    def next(self, request, response):
        if not self.lock.acquire(blocking=False):
            response.message = 'Mission busy'
            return response
        try:
            response.message = self.perform()
            response.success = True
        except Exception as ex:
            self.sequence.fail()
            self.cancel.set()
            self.stop_pending()
            response.message = str(ex)
        finally:
            self.lock.release()
            self.publish_status()
        return response

    def reset(self, request, response):
        if not self.lock.acquire(blocking=False):
            response.message = 'Busy: stop first and wait for active command to finish'
            return response
        try:
            self.cancel.clear()
            if self.stop_future is not None:
                self.wait(self.stop_future, self.param('operation_timeout'))
                self.stop_future = None
            if self.rearm.service_is_ready():
                self.call(self.rearm, Trigger.Request())
            if self.service_mode() and self.gripper_rearm.service_is_ready():
                self.call(self.gripper_rearm, Trigger.Request())
            self.sequence = Sequence()
            self.workspace_goal = self.grasp = None
            response.success = True
            response.message = 'Sequence reset; motion latch rearmed; robot/grip/payload state unchanged'
        except Exception as ex:
            self.cancel.set()
            response.message = str(ex)
        finally:
            self.lock.release()
        return response

    def stop_mission(self, request, response):
        self.cancel.set()
        self.stop_pending()
        response.success = True
        response.message = 'Stop requested; physical stop must be confirmed before reset'
        return response

    def goal(self, request):
        # Reserve the mission lock before acceptance to exclude concurrent run/step calls.
        if request.cable_ids or request.port_ids or not self.lock.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_goal(self, handle):
        self.cancel.set()
        self.stop_pending()
        return CancelResponse.ACCEPT

    def execute(self, handle):
        result = ExecuteTask.Result()
        try:
            while self.sequence.next_step != 'complete':
                handle.publish_feedback(ExecuteTask.Feedback(stage=self.sequence.next_step))
                self.perform()
            result.success = True
            result.reason = 'Pickup and transfer complete; cable hold is not monitored'
            handle.succeed()
        except Exception as ex:
            self.sequence.fail()
            self.cancel.set()
            self.stop_pending()
            result.reason = str(ex)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            self.lock.release()
            self.publish_status()
        return result

def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.stop_pending()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
