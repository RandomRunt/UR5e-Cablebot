"""Cable cycle driven by the eye-in-hand D435, for any cable and port box orientation.

Stages are in sequence.py. From home the D435 locates the cables and the port box. The
robot goes above the cable, refines the grasp from close up, picks with a straight
descent, lifts, stops above the box (waypoint 2) and checks the ports from close up.
The gripper turns once, above the port; the plug then descends straight in. Insertion
is position-only (no force sensing): only the held plug may touch the box, and only
during the insert stage. port_source:=urdf uses the fixed URDF port frames instead.
"""
import copy
import json
import math
import statistics
import threading
import time
from collections import deque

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
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, PortDetection
from cablebot_interfaces.srv import GripperControl, MoveToNamed, MoveToPose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from .geometry import make_pose, pick_tool_q, plug_tip_yaw, port_tcp_pose, q_multiply, q_normalise, q_rotate
from .sequence import STEPS, Sequence

class MissionController(Node):
    def __init__(self):
        super().__init__('mission_controller')
        defaults = dict(frame='base_link', observation_timeout=5.0, operation_timeout=45.0,
                        max_observation_age=2.0, min_confidence=0.5,
                        open_width=0.04, closed_width=0.0, grip_effort=10.0,
                        tcp_z_offset=0.0, grasp_min_tcp_height=0.014,
                        tcp_frame='gripper_tcp', camera_frame='camera_link',
                        staging_clearance=0.10, use_detected_yaw=True,
                        # D435 scan: frames averaged per observation, and search positions.
                        observation_samples=3, cable_match_distance=0.06,
                        waypoint_height=0.18,       # m, TCP above the cable before the close-up
                        port_view_height=0.32,      # m, camera above the box top for the port check
                        port_source='detection',    # or 'urdf' (fixed frames, port_frame_*)
                        gripper_interface='action', # or 'control' (/gripper/control OPEN/CLOSE)
                        update_planning_scene=True,
                        require_cable_direction=False,  # wait for a detection with the plug direction
                        waypoint_min_height=0.12,       # m; lowest waypoint 1 tried (camera about 0.25 m up)
                        # Force-guarded grasp descent: stop when the finger tips touch the table.
                        contact_descent=False,
                        wrench_topic='/force_torque_sensor_broadcaster/wrench',
                        contact_force_threshold=4.0,    # N change from the resting reading
                        contact_force_sign=-1.0,        # table contact makes force z more negative (UR5e, tool0_controller)
                        table_z=0.0,                    # m, table top in base_link (model)
                        tcp_above_fingertips=0.010,     # m, TCP above the finger tips
                        contact_start_height=0.02,      # m above the expected contact: slow search starts here
                        contact_search_depth=0.008,     # m below the expected contact: no contact by then = fail
                        contact_early_margin=0.006,     # m; contact higher than this above expected = on the cable
                        contact_backoff=0.0,            # m up after contact, then grip; 0 = grip where it stopped
                        contact_velocity_scale=0.005,   # slow search
                        tool_quaternion=[1.0, 0.0, 0.0, 0.0],
                        pickup_orientation_calibrated=False,
                        # Full cycle.
                        start_home=True, repeat=False,
                        # A failed stage is tried again this many times before the mission fails.
                        stage_retries=3, retry_delay=1.0,
                        port_frame_usb_a='port_usb_a', port_frame_rj45='port_rj45',
                        # Correction added to every detected/URDF port position (m, base_link
                        # x, y): measured gap from where the plug tip arrived to the opening.
                        port_offset=[0.0, 0.0],
                        # Insert from the robot side instead of the far side, per connector
                        # type, when the plug arrives the wrong way round (keying is not detected).
                        port_flip_usb_a=False, port_flip_rj45=False,
                        # Use the other heading when the preferred one cannot be reached. That
                        # turns the plug 180 deg (wrong way round for a keyed plug); off = fail instead.
                        port_reverse_fallback=True,
                        # Tool orientation in the port frame. Default assumes the plug
                        # tip points along -tool x at pickup (tool z down, tool x along
                        # the cable); use [0, -1.5708, 0] if the tip points along +x.
                        port_grasp_rpy=[0.0, math.pi/2, 0.0],
                        plug_tip_offset=0.028,      # m, TCP (grasp centre) to plug tip
                        pre_insert_height=0.03,     # m, tip above port after free-space move
                        align_height=0.005,         # m, tip above port after Cartesian align
                        insertion_depth=0.010,      # m, tip below port opening when seated
                        retreat_height=0.03,        # m, straight up after release
                        insertion_velocity_scale=0.01)  # slow, position-only insertion
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.group = ReentrantCallbackGroup()
        self.sequence = Sequence()
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.connectors = deque(maxlen=60)
        self.boxes = deque(maxlen=30)
        self.ports = deque(maxlen=60)
        self.cable_scan = None
        self.box = None
        self.port = None
        self.grasp = None
        self.depth_after_ns = 0
        self.active_grip = None
        self.stop_future = None
        self.status_pub = self.create_publisher(String, '/task_status', 10)
        self.create_subscription(ConnectorDetection, '/cable_pose', self.connectors.append, 20,
                                 callback_group=self.group)
        self.create_subscription(BoxDetection, '/port_box_pose', self.boxes.append, 10,
                                 callback_group=self.group)
        self.create_subscription(PortDetection, '/port_pose', self.ports.append, 20,
                                 callback_group=self.group)
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=self.group)
        self.gripper_control = self.create_client(GripperControl, '/gripper/control', callback_group=self.group)
        self.gripper_rearm = self.create_client(Trigger, '/gripper/rearm', callback_group=self.group)
        self.move = self.create_client(MoveToPose, '/motion/move', callback_group=self.group)
        self.stop = self.create_client(Trigger, '/motion/stop', callback_group=self.group)
        self.rearm = self.create_client(Trigger, '/motion/rearm', callback_group=self.group)
        self.payload = self.create_client(SetBool, '/motion/held_connector', callback_group=self.group)
        self.named = self.create_client(MoveToNamed, '/motion/named', callback_group=self.group)
        self.contact = self.create_client(SetBool, '/motion/insertion_contact', callback_group=self.group)
        self.table_contact = self.create_client(SetBool, '/motion/table_contact', callback_group=self.group)
        self.wrench = deque(maxlen=1000)      # (monotonic time, force z)
        self.contact_armed = False
        self.contact_z = None
        self.contact_baseline = 0.0
        if self.param('contact_descent'):
            from geometry_msgs.msg import WrenchStamped
            from rclpy.qos import qos_profile_sensor_data
            self.create_subscription(WrenchStamped, self.param('wrench_topic'), self.on_wrench,
                                     qos_profile_sensor_data, callback_group=self.group)
        self.connector_type = None
        self.seated = None
        self.gripper = ActionClient(self, GripperCommand, '/gripper_command', callback_group=self.group)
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

    def observe(self, name, source, position_of, after_ns=0, near=None, accept=None):
        """Average recent detections of one object. Returns (latest message, x, y).

        `near` selects the object closest to a point, otherwise the one closest to the
        robot base. Several frames must agree, so a one-frame false detection is ignored.
        """
        needed = max(1, int(self.param('observation_samples')))
        reference = near if near is not None else (0.0, 0.0)
        limit = float(self.param('cable_match_distance'))
        end = time.monotonic() + self.param('observation_timeout')
        while time.monotonic() < end and not self.cancel.is_set():
            messages = [m for m in list(source) if self.fresh(m, after_ns) and (accept is None or accept(m))]
            if messages:
                distance = lambda m: math.dist(position_of(m)[:2], reference)
                best = min(messages, key=distance)
                if near is None or distance(best) <= limit:
                    target = position_of(best)[:2]
                    group = [m for m in messages if math.dist(position_of(m)[:2], target) <= 0.02]
                    if len(group) >= needed:
                        xs = [position_of(m)[0] for m in group]
                        ys = [position_of(m)[1] for m in group]
                        return copy.deepcopy(group[-1]), statistics.median(xs), statistics.median(ys)
            time.sleep(0.02)
        raise RuntimeError(f'No fresh, confident {name} observation')

    def observe_cable(self, after_ns=0, near=None, need_direction=True):
        # Needed at the scan only: move_cable lines the gripper up with it, and a close-up
        # without direction keeps that orientation (the camera may not see the whole plug end).
        need = need_direction and self.param('require_cable_direction') and self.param('use_detected_yaw')
        try:
            msg, x, y = self.observe('cable', self.connectors, lambda m: self.as_base(m.header, m.grasp_pose.position),
                                     after_ns, near, accept=(lambda m: m.orientation_resolved) if need else None)
        except RuntimeError:
            if need:
                raise RuntimeError('No cable detection with the plug direction: the gripper is never '
                                   'lined up without it. Check the cable is fully visible on the table')
            raise
        if msg.connector_type not in ('usb_a', 'rj45'):
            raise RuntimeError('Cable type is unknown: label the plug or set default_connector_type')
        if msg.header.frame_id == self.param('frame'):
            msg.grasp_pose.position.x, msg.grasp_pose.position.y = x, y
        return msg

    def observe_box(self, after_ns=0):
        msg, x, y = self.observe('port box', self.boxes, lambda m: (m.pose.position.x, m.pose.position.y), after_ns)
        msg.pose.position.x, msg.pose.position.y = x, y
        return msg

    def as_base(self, header, point):
        """Point in the mission frame. Detections normally arrive in it already."""
        if header.frame_id == self.param('frame'):
            return (point.x, point.y, point.z)
        t = self.tf.lookup_transform(self.param('frame'), header.frame_id, rclpy.time.Time.from_msg(header.stamp))
        r, tr = t.transform.rotation, t.transform.translation
        v = q_rotate((r.x, r.y, r.z, r.w), (point.x, point.y, point.z))
        return (v[0] + tr.x, v[1] + tr.y, v[2] + tr.z)

    def update_scene(self, box):
        """Move the port box collision objects to where the D435 sees the box."""
        if not self.param('update_planning_scene') or not self.scene.service_is_ready():
            self.get_logger().warning('Planning scene not updated with the detected port box')
            return
        p, o = box.pose.position, box.pose.orientation
        q = q_normalise((o.x, o.y, o.z, o.w))
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        top = float(p.z)
        for name, size, centre_z in (('pc_case', (box.length, box.width, top), top/2),
                                     ('backplate', (box.length, box.width, 0.004), top - 0.002)):
            obj = CollisionObject(id=name, operation=CollisionObject.ADD)
            obj.header.frame_id = self.param('frame')
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])]
            obj.primitive_poses = [make_pose((p.x, p.y, centre_z), q)]
            scene.world.collision_objects.append(obj)
        result = self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)), self.param('operation_timeout'))
        if not result.success:
            raise RuntimeError('MoveIt rejected the detected port box')
        self.get_logger().info('Port box at (%.3f, %.3f), top %.3f, yaw %.1f deg' % (
            p.x, p.y, top, math.degrees(2*math.atan2(q[2], q[3]))))

    def move_to(self, pose, cartesian=False, follow_up=None, velocity_scale=0.0, execute=True):
        request = MoveToPose.Request(target=pose, cartesian=cartesian, execute=execute,
                                     velocity_scale=float(velocity_scale))
        if follow_up is not None:
            request.follow_up.x, request.follow_up.y, request.follow_up.z = follow_up
        self.call(self.move, request)

    def stamped(self, pose):
        target = PoseStamped(pose=pose)
        target.header.frame_id = self.param('frame')
        return target

    def urdf_port(self):
        frame = self.param('port_frame_' + self.connector_type)
        try:
            t = self.tf.lookup_transform(self.param('frame'), frame, rclpy.time.Time())
        except Exception as ex:
            raise RuntimeError(f'No URDF port frame {frame}: {ex}')
        tr, r = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), q_normalise((r.x, r.y, r.z, r.w))

    def detected_port(self, after_ns):
        msg, x, y = self.observe('%s port' % self.connector_type, self.ports,
                                 lambda m: (m.pose.position.x, m.pose.position.y), after_ns,
                                 accept=lambda m: m.connector_type == self.connector_type)
        o = msg.pose.orientation
        return (x, y, msg.pose.position.z), q_normalise((o.x, o.y, o.z, o.w))

    def tcp_at_port(self, tip_height, q=None):
        xyz, port_q = self.port
        pose = port_tcp_pose(xyz, q or port_q, self.param('port_grasp_rpy'), self.param('plug_tip_offset'), tip_height)
        return self.stamped(pose)

    def port_headings(self):
        """The two ways to face the port (plug pointing down, wide side along the opening).

        The flange sits on the side opposite the port's +x. Prefer the flange on the far
        side of the port from the robot: the arm then reaches over in its normal posture.
        """
        xyz, q = self.port
        turned = q_normalise(q_multiply(q, (0.0, 0.0, 1.0, 0.0)))
        toward_base = (-xyz[0], -xyz[1], 0.0)
        facing = lambda c: sum(a*b for a, b in zip(q_rotate(c, (1.0, 0.0, 0.0)), toward_base))
        order = sorted((q, turned), key=facing, reverse=True)
        if self.param('port_flip_' + self.connector_type):
            order.reverse()
        return order

    def staging_above_port(self, q=None):
        """Insertion-oriented TCP pose straight above the port, and the pre-insert pose."""
        pre = self.tcp_at_port(self.param('pre_insert_height'), q)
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

    def above_box_pose(self):
        """Waypoint 2: gripper orientation unchanged, D435 centred above the port box."""
        p = self.box.pose.position
        try:
            tcp, q = self.tcp_now()
            t = self.tf.lookup_transform(self.param('frame'), self.param('camera_frame'), rclpy.time.Time())
            camera = t.transform.translation
            offset = (camera.x - tcp[0], camera.y - tcp[1], camera.z - tcp[2])
        except Exception:
            # No robot model publishing TF (the pure mock backend).
            offset, q = (0.0, 0.0, 0.0), tuple(self.param('tool_quaternion'))
        height = p.z + self.param('port_view_height')
        return self.stamped(make_pose((p.x - offset[0], p.y - offset[1], height - offset[2]), q))

    def above_cable_pose(self, height=None):
        """Waypoint 1: straight above the grasp, already facing the plug direction."""
        above = copy.deepcopy(self.grasp)
        above.pose.position.z = self.param('waypoint_height') if height is None else height
        return above

    def move_above_grasp(self):
        """Waypoint 1 at the highest height from which a straight descent works.

        A cable close to the base makes the arm lean back to rise straight up, which the
        safety planes forbid at the full height; lower is then the only flip-free way.
        follow_up = the descent, so the arm configuration suits both moves.
        """
        reason = ''
        for height in self.above_heights():
            above = self.above_cable_pose(height)
            a, b = above.pose.position, self.grasp.pose.position
            try:
                self.move_to(above, follow_up=(b.x - a.x, b.y - a.y, b.z - a.z), execute=False)
            except RuntimeError as ex:
                reason = str(ex)
                continue
            self.move_to(above, follow_up=(b.x - a.x, b.y - a.y, b.z - a.z))
            self.above_height = height
            if height < self.param('waypoint_height'):
                self.get_logger().info('Above the cable at %.2f m: the full height needs a wrist flip' % height)
            return
        raise RuntimeError(f'No straight approach to the cable from any waypoint height: {reason}')

    def above_heights(self):
        top = float(self.param('waypoint_height'))
        lowest = min(top, float(self.param('waypoint_min_height')))
        heights = [top]
        while heights[-1] - 0.03 >= lowest - 1e-6:
            heights.append(round(heights[-1] - 0.03, 3))
        return heights

    def gripper_command(self, command):
        """Teensy OPEN/CLOSE, rearming and homing first when the firmware asks for it.

        After power-up the firmware refuses motion until REARM, and (newer firmware) until
        HOME. Each is done at most once per command, and only when its refusal is reported.
        """
        done = set()
        while True:
            try:
                self.call(self.gripper_control, GripperControl.Request(command=command))
                return
            except RuntimeError as ex:
                text = str(ex)
                if 'REARM' in text and 'rearm' not in done:
                    done.add('rearm')
                    self.get_logger().info('Gripper not armed: sending REARM')
                    self.call(self.gripper_rearm, Trigger.Request())
                elif 'Unhomed' in text and 'home' not in done and command != 'HOME':
                    done.add('home')
                    self.get_logger().info('Gripper not homed: sending HOME')
                    self.call(self.gripper_control, GripperControl.Request(command='HOME'))
                else:
                    raise

    def grip(self, width, require_object=False):
        if self.param('gripper_interface') == 'control':
            # Teensy OPEN/CLOSE: completion only, no measured width or object contact.
            command = 'CLOSE' if require_object else 'OPEN'
            self.gripper_command(command)
            return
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
            # Always the same way round (tip along -tool x): insertion relies on it.
            q.x, q.y, q.z, q.w = pick_tool_q(yaw)
            self.get_logger().info('Plug tip direction %.1f deg; grasping across it' % math.degrees(yaw))
            return pose
        try:
            # Direction unresolved: keep the current gripper orientation.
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

    def on_wrench(self, msg):
        fz = float(msg.wrench.force.z)
        if not math.isfinite(fz):
            return  # e.g. fake hardware's broadcaster, or the driver before it is connected
        self.wrench.append((time.monotonic(), fz))
        if self.contact_armed and self.contact_z is None:
            change = float(self.param('contact_force_sign'))*(fz - self.contact_baseline)
            if change > float(self.param('contact_force_threshold')):
                try:
                    self.contact_z = self.tcp_now()[0][2]
                except RuntimeError:
                    self.contact_z = float('nan')
                self.stop.call_async(Trigger.Request())
                self.get_logger().info('Table contact: force z %.1f N (rest %.1f N)' % (fz, self.contact_baseline))

    def force_baseline(self):
        """Median force z over the last 0.5 s, robot stationary."""
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            recent = [fz for t, fz in list(self.wrench) if time.monotonic() - t < 0.5]
            if len(recent) >= 5:
                return statistics.median(recent)
            time.sleep(0.05)
        raise RuntimeError('No force readings on %s: is the UR driver running?' % self.param('wrench_topic'))

    def descend_to_contact(self):
        """Straight down until the finger tips touch the table, stop there (optional back-off) and grip."""
        expected = self.param('table_z') + self.param('tcp_above_fingertips')  # TCP z at table contact
        start = copy.deepcopy(self.grasp)
        start.pose.position.z = expected + self.param('contact_start_height')
        self.move_to(start, cartesian=True)
        time.sleep(0.3)
        self.contact_baseline = self.force_baseline()
        end = copy.deepcopy(self.grasp)
        end.pose.position.z = expected - self.param('contact_search_depth')
        allowed = self.call(self.table_contact, SetBool.Request(data=True))
        if not allowed.success:
            raise RuntimeError(f'Table contact not allowed: {allowed.message}')
        try:
            self.contact_z = None
            self.contact_armed = True
            try:
                self.move_to(end, cartesian=True, velocity_scale=self.param('contact_velocity_scale'))
            except RuntimeError:
                if self.contact_z is None:
                    raise
            finally:
                self.contact_armed = False
            if self.contact_z is None:
                raise RuntimeError('No table contact within %.0f mm below the expected table: check the table '
                                   'height and the force readings' % (1000*self.param('contact_search_depth')))
            if not math.isfinite(self.contact_z):
                raise RuntimeError('Contact detected but the TCP position is unknown')
            self.call(self.rearm, Trigger.Request())
            backoff = self.param('contact_backoff')
            if backoff > 0.0:
                back = copy.deepcopy(self.grasp)
                back.pose.position.z = self.contact_z + backoff
                self.move_to(back, cartesian=True, velocity_scale=self.param('contact_velocity_scale'))
                grip_z = back.pose.position.z
            else:
                # Stay where the arm stopped on contact: grip there, no further motion.
                time.sleep(0.2)
                grip_z = self.tcp_now()[0][2]
        finally:
            self.table_contact.call_async(SetBool.Request(data=False))
        error = self.contact_z - expected
        self.get_logger().info('Finger tips on the table at TCP z %.4f m (%+.1f mm from the model)'
                               % (self.contact_z, 1000*error))
        if error > self.param('contact_early_margin'):
            raise RuntimeError('Contact %.0f mm above the expected table: probably a finger on the cable. '
                               'Not gripping' % (1000*error))
        self.get_logger().info('Gripping at TCP z %.4f m (stopped on contact)' % grip_z
                               if self.param('contact_backoff') <= 0.0 else 'Gripping at TCP z %.4f m' % grip_z)
        self.grasp.pose.position.z = grip_z

    def log_grasp(self, label):
        p, q = self.grasp.pose.position, self.grasp.pose.orientation
        yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))
        self.get_logger().info('%s grasp target (%.3f, %.3f, %.3f), gripper yaw %.1f deg'
                               % (label, p.x, p.y, p.z, yaw))

    def perform(self):
        stage = self.sequence.next_step
        if self.sequence.failed or self.cancel.is_set():
            raise RuntimeError('Mission stopped/failed; inspect state, then reset')
        if stage == 'complete':
            if self.param('repeat'):
                self.sequence.restart()
                self.publish_status()
                return 'complete: starting next cable (repeat)'
            return 'complete: cable inserted and released; robot at home'
        if stage == 'home':
            if self.param('start_home'):
                self.call(self.named, MoveToNamed.Request(name='home', execute=True))
        elif stage == 'scan_workspace':
            scan_after = self.get_clock().now().nanoseconds
            self.box = self.observe_box(scan_after)
            self.update_scene(self.box)
            msg = self.observe_cable(scan_after)
            self.cable_scan = msg
            self.grasp = self.grasp_in_base(msg)
            self.connector_type = msg.connector_type
            self.log_grasp('Scan')
            self.get_logger().info(f'Scan: {msg.connector_type} cable, port box located')
        elif stage == 'move_cable':
            self.move_above_grasp()
            self.depth_after_ns = self.get_clock().now().nanoseconds
        elif stage == 'observe_depth':
            # Close-up: much better position and direction than the view from home.
            g = self.grasp.pose.position
            msg = self.observe_cable(self.depth_after_ns, near=(g.x, g.y), need_direction=False)
            self.grasp = self.grasp_in_base(msg)
            self.connector_type = msg.connector_type
            self.log_grasp('Close-up')
            self.get_logger().info(f'Close-up: {msg.connector_type} grasp refined')
        elif stage == 'open_gripper':
            self.grip(self.param('open_width'))
        elif stage == 'approach':
            if not self.param('pickup_orientation_calibrated'):
                raise RuntimeError('Set pickup_orientation_calibrated after validating TCP/orientation')
            # Correct for the close-up, still high up, then straight down.
            self.move_above_grasp()
            if self.param('contact_descent'):
                self.descend_to_contact()
            else:
                self.move_to(self.grasp, cartesian=True)
        elif stage == 'close_gripper':
            self.grip(self.param('closed_width'), require_object=True)
            self.call(self.payload, SetBool.Request(data=True))
        elif stage == 'lift':
            lift = copy.deepcopy(self.grasp)
            lift.pose.position.z = getattr(self, 'above_height', self.param('waypoint_height'))
            self.move_to(lift, cartesian=True)
        elif stage == 'move_fixture':
            # Waypoint 2: above the box from the scan, gripper still pointing down.
            self.move_to(self.above_box_pose())
            self.depth_after_ns = self.get_clock().now().nanoseconds
        elif stage == 'observe_ports':
            if self.param('port_source') == 'urdf':
                self.port = self.urdf_port()
            else:
                self.box = self.observe_box(self.depth_after_ns)
                self.update_scene(self.box)
                self.port = self.detected_port(self.depth_after_ns)
            dx, dy = (float(v) for v in self.param('port_offset'))
            x, y, z = self.port[0]
            self.port = ((x + dx, y + dy, z), self.port[1])
            self.get_logger().info('%s port at (%.3f, %.3f, %.3f), insertion target (%.3f, %.3f) with port_offset'
                                   % (self.connector_type, x, y, z, x + dx, y + dy))
        elif stage == 'move_insert':
            # Turn the gripper once, here, high above the port; the rest is straight
            # down. Test each heading first so a blocked one never starts moving.
            # follow_up = the descent, so the arm configuration suits both moves.
            reason = 'no heading'
            headings = self.port_headings()
            if not self.param('port_reverse_fallback'):
                headings = headings[:1]
            for k, q in enumerate(headings):
                staging, _ = self.staging_above_port(q)
                # To the align height: the whole descent before contact is allowed.
                a, b = staging.pose.position, self.tcp_at_port(self.param('align_height'), q).pose.position
                follow_up = (b.x - a.x, b.y - a.y, b.z - a.z)
                try:
                    self.move_to(staging, follow_up=follow_up, execute=False)
                except RuntimeError as ex:
                    reason = str(ex)
                    continue
                self.move_to(staging, follow_up=follow_up)
                self.port = (self.port[0], q)
                side = 'far' if (k == 0) != bool(self.param('port_flip_' + self.connector_type)) else 'robot'
                self.get_logger().info('Inserting %s from the %s side%s' % (
                    self.connector_type, side, '' if k == 0 else ' (preferred side unreachable: PLUG TURNED 180 DEG)'))
                break
            else:
                if len(headings) == 1:
                    raise RuntimeError(f'{self.connector_type} port cannot be reached from the preferred side '
                                       f'(port_flip_{self.connector_type}={self.param("port_flip_" + self.connector_type)}); '
                                       f'move the box or allow port_reverse_fallback (plug turns 180 deg): {reason}')
                raise RuntimeError(f'Port cannot be reached in either heading: {reason}')
        elif stage == 'pre_insert':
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

    def perform_with_retries(self, report=None, give_up=None):
        """perform() for the next stage, retried up to stage_retries times.

        Not retried after a stop/cancel or when give_up(error) is true. The final error
        names the stage, the number of attempts and the last reason.
        """
        stage = self.sequence.next_step
        retries = max(0, int(self.param('stage_retries')))
        for attempt in range(retries + 1):
            try:
                return self.perform()
            except Exception as ex:
                reason = str(ex)
                if self.cancel.is_set() or self.sequence.failed or (give_up and give_up(ex)):
                    raise
                if attempt == retries:
                    raise RuntimeError(f'{stage} failed after {retries + 1} attempts: {reason}') from ex
                self.get_logger().warn(f'{stage} failed (attempt {attempt + 1} of {retries + 1}): {reason}; retrying')
                if report:
                    report(f'{stage} (retry {attempt + 1}/{retries}: {reason})')
                if self.rearm.service_is_ready():
                    try:
                        self.call(self.rearm, Trigger.Request())
                    except Exception:
                        pass
                end = time.monotonic() + float(self.param('retry_delay'))
                while time.monotonic() < end and not self.cancel.is_set():
                    time.sleep(0.05)
                if self.cancel.is_set():
                    raise RuntimeError(f'{stage} stopped during retry; last error: {reason}') from ex

    def stop_pending(self):
        if not rclpy.ok():
            return
        if self.stop.service_is_ready():
            self.stop_future = self.stop.call_async(Trigger.Request())
        if self.active_grip is not None:
            self.active_grip.cancel_goal_async()

    def next(self, request, response):
        if not self.lock.acquire(blocking=False):
            response.message = 'Mission busy'
            return response
        try:
            response.message = self.perform_with_retries()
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
            self.sequence = Sequence()
            self.cable_scan = self.box = self.port = self.grasp = self.seated = self.connector_type = None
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
                # Repeat mode ends cleanly when no further cable is observed (no retries).
                no_more_cables = lambda ex, stage=stage: (stage == 'scan_workspace' and self.sequence.cycle > 0
                                                          and 'No fresh' in str(ex))
                try:
                    self.perform_with_retries(
                        report=lambda text: handle.publish_feedback(ExecuteTask.Feedback(stage=text)),
                        give_up=no_more_cables)
                except RuntimeError as ex:
                    if no_more_cables(ex):
                        self.sequence.index = len(STEPS)
                        break
                    raise
            result.success = True
            result.reason = 'Cable cycle complete: inserted, released, robot at home'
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
