"""Cable cycle: home, observe, grip, transfer, rotate, insert into URDF port, release.

Stages are in sequence.py. Ports come from the hardcoded URDF/TF frames
(cablebot_description/config/workcell.yaml) chosen by the detected connector
type. Insertion is position-only (no force sensing): slow Cartesian moves, with
only the held plug allowed to touch the backplate during the insert stage.
"""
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
from cablebot_interfaces.msg import ConnectorDetection, GripperTelemetry
from cablebot_interfaces.srv import GripperControl, MoveToNamed, MoveToPose
from .geometry import (make_pose, pick_tool_q, plug_tip_yaw, port_tcp_pose, q_from_rpy, q_multiply,
                       q_normalise)
from .sequence import STEPS, Sequence

# Stages that command the gripper or rely on it being healthy.
GRIPPER_STAGES = ('open_gripper', 'approach', 'close_gripper', 'lift', 'move_fixture',
                  'pre_insert', 'insert', 'release')

class MissionController(Node):
    def __init__(self):
        super().__init__('mission_controller')
        defaults = dict(frame='base_link', observation_timeout=5.0, operation_timeout=45.0,
                        max_observation_age=2.0, min_confidence=0.5,
                        open_width=0.032, closed_width=0.0, grip_effort=10.0,
                        pregrasp_height=0.06, tcp_z_offset=0.0, grasp_min_tcp_height=0.005,
                        tcp_frame='gripper_tcp', staging_clearance=0.10, use_detected_yaw=False,
                        tool_quaternion=[1.0, 0.0, 0.0, 0.0],
                        pickup_orientation_calibrated=False,
                        # Full cycle (insertion into hardcoded URDF port frames).
                        start_home=True, repeat=False,
                        port_frame_usb_a='port_usb_a', port_frame_rj45='port_rj45',
                        # Tool orientation in the port frame. Default assumes the plug
                        # tip points along -tool x at pickup (tool z down, tool x along
                        # the cable); use [0, -1.5708, 0] if the tip points along +x.
                        port_grasp_rpy=[0.0, math.pi/2, 0.0],
                        plug_tip_offset=0.028,      # m, TCP (grasp centre) to plug tip
                        pre_insert_height=0.03,     # m, tip above port after free-space move
                        align_height=0.005,         # m, tip above port after Cartesian align
                        insertion_depth=0.010,      # m, tip below port opening when seated
                        retreat_height=0.03,        # m, straight up after release
                        insertion_velocity_scale=0.01,  # slow, position-only insertion
                        gripper_interface='action', gripper_telemetry_timeout=2.0,
                        # TCP position where the D435 looks for the cable (base_link).
                        observation_position=[0.177, 0.25, 0.195],
                        # detection: wait for /cable_pose. demo: fixed position, nothing observed.
                        connector_source='detection',
                        demo_connector_position=[0.25, 0.25, 0.005], demo_connector_type='usb_a')
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        if self.param('gripper_interface') not in ('action', 'service'):
            raise ValueError('gripper_interface must be action or service')
        if self.param('connector_source') not in ('detection', 'demo'):
            raise ValueError('connector_source must be detection or demo')
        self.group = ReentrantCallbackGroup()
        self.sequence = Sequence()
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.connector = None
        self.grasp = None
        self.grasp_flipped = False  # plug tip along +tool x (gripper turned 180 deg)
        self.depth_after_ns = 0
        self.active_grip = None
        self.stop_future = None
        self.gripper_telemetry = None
        self.gripper_telemetry_time = 0.0
        self.status_pub = self.create_publisher(String, '/task_status', 10)
        self.create_subscription(ConnectorDetection, '/cable_pose',
                                 lambda msg: setattr(self, 'connector', msg), 10,
                                 callback_group=self.group)
        self.move = self.create_client(MoveToPose, '/motion/move', callback_group=self.group)
        self.stop = self.create_client(Trigger, '/motion/stop', callback_group=self.group)
        self.rearm = self.create_client(Trigger, '/motion/rearm', callback_group=self.group)
        self.payload = self.create_client(SetBool, '/motion/held_connector', callback_group=self.group)
        self.named = self.create_client(MoveToNamed, '/motion/named', callback_group=self.group)
        self.contact = self.create_client(SetBool, '/motion/insertion_contact', callback_group=self.group)
        self.connector_type = None
        self.seated = None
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

    def move_to(self, pose, cartesian=False, follow_up=None, velocity_scale=0.0):
        request = MoveToPose.Request(target=pose, cartesian=cartesian, execute=True,
                                     velocity_scale=float(velocity_scale))
        if follow_up is not None:
            request.follow_up.x, request.follow_up.y, request.follow_up.z = follow_up
        self.call(self.move, request)

    def stamped(self, pose):
        target = PoseStamped(pose=pose)
        target.header.frame_id = self.param('frame')
        return target

    def port_pose(self):
        frame = self.param('port_frame_' + self.connector_type)
        try:
            t = self.tf.lookup_transform(self.param('frame'), frame, rclpy.time.Time())
        except Exception as ex:
            raise RuntimeError(f'No URDF port frame {frame}: {ex}')
        tr, r = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), q_normalise((r.x, r.y, r.z, r.w))

    def tcp_at_port(self, tip_height):
        xyz, q = self.port_pose()
        pose = port_tcp_pose(xyz, q, self.param('port_grasp_rpy'), self.param('plug_tip_offset'), tip_height)
        if self.grasp_flipped:
            # Plug tip along +tool x: same plug pose, gripper turned 180 deg about its axis.
            o = pose.orientation
            o.x, o.y, o.z, o.w = q_multiply((o.x, o.y, o.z, o.w), (0.0, 0.0, 1.0, 0.0))
        return self.stamped(pose)

    def staging_above_port(self):
        """Insertion-oriented TCP pose straight above the port (and the pre-insert pose).

        Height: `staging_clearance` above the pre-insert pose. (Staging at waypoint 2's
        travel height put the arm almost straight over the far side of the box, where
        it had to flip the wrist; 10 cm above the pre-insert pose reaches comfortably.)
        """
        pre = self.tcp_at_port(self.param('pre_insert_height'))
        staging = copy.deepcopy(pre)
        staging.pose.position.z = pre.pose.position.z + self.param('staging_clearance')
        return staging, pre

    def tcp_now(self):
        try:
            t = self.tf.lookup_transform(self.param('frame'), self.param('tcp_frame'), rclpy.time.Time())
        except Exception as ex:
            raise RuntimeError(f'No TCP transform: {ex}')
        tr, r = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), q_normalise((r.x, r.y, r.z, r.w))

    def demo_connector(self):
        msg = ConnectorDetection()
        msg.header.frame_id = self.param('frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.connector_type = self.param('demo_connector_type')
        msg.grasp_pose = make_pose(tuple(self.param('demo_connector_position')), (0.0, 0.0, 0.0, 1.0))
        self.get_logger().warning('Using the fixed demo connector position; nothing was detected')
        return msg

    def observation_pose(self):
        return make_pose(tuple(self.param('observation_position')),
                         q_normalise(tuple(self.param('tool_quaternion'))))

    def keep_orientation(self, waypoint):
        """Target at the waypoint position with the gripper's CURRENT orientation.

        The waypoints only need the gripper above the cable; their orientation is not
        task-relevant. The team wants the gripper orientation fixed from home until
        the cable is picked (it turns once, after the pick, on the way to the box).
        """
        position = waypoint.position
        try:
            xyz, q = self.tcp_now()
        except RuntimeError:
            # No robot model publishing TF (e.g. the pure mock backend): use the
            # waypoint's own orientation.
            return self.stamped(copy.deepcopy(waypoint))
        return self.stamped(make_pose((position.x, position.y, position.z), q))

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

    def command_gripper(self, command, connector_type=''):
        self.call(self.gripper_control,
                  GripperControl.Request(command=command, connector_type=connector_type))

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
        # A flat plug's top is only a few mm high, but the finger tips reach below
        # the TCP: never command the TCP so low that the fingers meet the table.
        pose.pose.position.z = max(pose.pose.position.z, self.param('grasp_min_tcp_height'))
        q = pose.pose.orientation
        if msg.orientation_resolved and self.param('use_detected_yaw'):
            # Detection +x = plug tip direction: grasp across the plug at its yaw.
            # Insertion is unaffected (the plug is fixed relative to the TCP).
            o = msg.grasp_pose.orientation
            tf_q = (0.0, 0.0, 0.0, 1.0)
            if msg.header.frame_id != base:
                r = tf.transform.rotation
                tf_q = (r.x, r.y, r.z, r.w)
            try:
                yaw = plug_tip_yaw(q_multiply(tf_q, (o.x, o.y, o.z, o.w)))
            except ValueError as ex:
                raise RuntimeError(str(ex))
            # Always the same way round (tip along -tool x). Gripping it the other way
            # (turned 180 deg) saves wrist turning at the pickup but costs 180 deg more
            # on the way to the port and back to home, so it never saves rotation over
            # a cycle (grasp_flipped/tcp_at_port keep supporting it if ever needed).
            self.grasp_flipped = False
            q.x, q.y, q.z, q.w = pick_tool_q(yaw)
            self.get_logger().info('Plug tip direction %.1f deg; grasping across it' % math.degrees(yaw))
            return pose
        self.grasp_flipped = False
        try:
            # Default: keep the gripper orientation it has had since home (the cable is
            # laid to match it); turning to the detected yaw is use_detected_yaw.
            _, now_q = self.tcp_now()
            q.x, q.y, q.z, q.w = now_q
            return pose
        except RuntimeError:
            pass  # no TCP TF (pure mock): fixed tool_quaternion below
        values = self.param('tool_quaternion')
        norm = math.sqrt(sum(v*v for v in values))
        if norm < 1e-6:
            raise RuntimeError('Invalid tool quaternion')
        q.x, q.y, q.z, q.w = [v/norm for v in values]
        return pose

    def perform(self):
        stage = self.sequence.next_step
        if self.sequence.failed or self.cancel.is_set():
            raise RuntimeError('Mission stopped/failed; inspect state, then reset')
        if stage == 'complete':
            if self.param('repeat'):
                self.sequence.restart()
                self.publish_status()
                return 'complete: starting next cable (repeat)'
            return 'complete: robot at home; grip and insertion are not verified'
        if self.service_mode() and stage in GRIPPER_STAGES:
            self.check_gripper()
        if stage == 'home':
            if self.param('start_home'):
                self.call(self.named, MoveToNamed.Request(name='home', execute=True))
        elif stage == 'move_cable':
            self.move_to(self.keep_orientation(self.observation_pose()))
            self.depth_after_ns = self.get_clock().now().nanoseconds
        elif stage == 'observe_depth':
            msg = (self.demo_connector() if self.param('connector_source') == 'demo'
                   else self.observe('connector', self.depth_after_ns))
            if msg.connector_type not in ('usb_a', 'rj45'):
                raise RuntimeError('Unsupported connector type')
            self.grasp = self.grasp_in_base(msg)
            self.connector_type = msg.connector_type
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
                self.command_gripper('CLOSE', self.connector_type)
                self.get_logger().warning('Open-loop CLOSE: cable grip is not verified')
            else:
                self.grip(self.param('closed_width'), require_object=True)
            self.call(self.payload, SetBool.Request(data=True))
        elif stage == 'lift':
            lift = copy.deepcopy(self.grasp)
            lift.pose.position.z += self.param('pregrasp_height')
            self.move_to(lift, cartesian=True)
            self.move_to(self.keep_orientation(self.observation_pose()))
        elif stage == 'move_fixture':
            # Turn the gripper horizontal (insertion orientation) during this high
            # transfer, so it never re-orients next to the port box.
            # Turn the gripper horizontal (insertion orientation) during this high
            # transfer, ending straight above the port; pre_insert then only descends.
            # (Waypoint 2 itself is in front of the ports, on the robot side: with the
            # gripper horizontal there the flange is too close to the robot base and the
            # arm has to fold elbow-down.) follow_up = the descent, so the same arm
            # configuration serves both.
            staging, pre = self.staging_above_port()
            a, b = staging.pose.position, pre.pose.position
            self.move_to(staging, follow_up=(b.x - a.x, b.y - a.y, b.z - a.z))
        elif stage == 'pre_insert':
            # Free-space move rotates the TCP so the plug points along the port axis;
            # follow_up makes MoveIt pick an arm configuration that can also do
            # the straight descent (otherwise the wrist may meet the table).
            # Straight down from the staging pose: plug already pointing at the port.
            self.move_to(self.tcp_at_port(self.param('pre_insert_height')), cartesian=True)
            self.move_to(self.tcp_at_port(self.param('align_height')), cartesian=True)
        elif stage == 'insert':
            self.call(self.contact, SetBool.Request(data=True))
            self.seated = self.tcp_at_port(-self.param('insertion_depth'))
            try:
                self.move_to(self.seated, cartesian=True,
                             velocity_scale=self.param('insertion_velocity_scale'))
            except Exception:
                self.contact.call_async(SetBool.Request(data=False))
                raise
        elif stage == 'release':
            if self.service_mode():
                self.command_gripper('OPEN')
            else:
                self.grip(self.param('open_width'))
            self.call(self.payload, SetBool.Request(data=False))
            self.call(self.contact, SetBool.Request(data=False))
        elif stage == 'retreat':
            up = copy.deepcopy(self.seated)
            up.pose.position.z += self.param('retreat_height')
            self.move_to(up, cartesian=True)
            # Back up to the staging pose above the port, still horizontal: the gripper
            # turns down only once, on the way home.
            staging, _ = self.staging_above_port()
            self.move_to(staging, cartesian=True)
        elif stage == 'return_home':
            self.call(self.named, MoveToNamed.Request(name='home', execute=True))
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
            self.grasp = self.seated = self.connector_type = None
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
            while True:
                stage = self.sequence.next_step
                if stage == 'complete':
                    if not self.param('repeat'):
                        break
                    self.sequence.restart()
                    continue
                handle.publish_feedback(ExecuteTask.Feedback(stage=stage))
                try:
                    self.perform()
                except RuntimeError as ex:
                    # Repeat mode ends cleanly when no further cable is observed.
                    if (stage == 'observe_depth' and self.sequence.cycle > 0
                            and 'No fresh' in str(ex)):
                        self.sequence.index = len(STEPS)
                        break
                    raise
            result.success = True
            result.reason = 'Cable cycle complete; grip and insertion are not verified'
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
