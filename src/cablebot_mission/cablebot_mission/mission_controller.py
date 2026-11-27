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
import re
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
from cablebot_interfaces.msg import BoxDetection, ConnectorDetection, GripperTelemetry, PortDetection
from cablebot_interfaces.srv import GripperControl, MoveToNamed, MoveToPose, SelectTarget
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from . import depth_reference
from .geometry import make_pose, pick_tool_q, plug_tip_yaw, port_tcp_pose, q_multiply, q_normalise, q_rotate
from .sequence import STEPS, Sequence
from .targets import ChoiceConflict, NothingLeft, Targets, leftmost_key


class InsertionCheckFailed(RuntimeError):
    """The force check found the plug not seated; the plug was lifted back out. Not retried."""

class WrongPorts(RuntimeError):
    """The close-up of the port box shows ports, but no open one of the cable's type: look
    for the right port from home again instead of retrying the same view."""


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
                        chosen_port_distance=0.012,     # m: a port chosen on the map must be seen this close to the chosen point (half the 24 mm port pitch)
                        waypoint_height=0.18,       # m, TCP above the cable before the close-up
                        port_view_height=0.32,      # m, camera above the box top for the port check
                        # refine_port: a second look with the camera straight above the chosen
                        # port (camera height above the box top; 0 = port_view_height). A result
                        # further than port_refine_max from the first one is not used.
                        port_refine=True, port_refine_height=0.0, port_refine_max=0.012,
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
                        # After the pick: when no collision-free way to the port can be planned
                        # (the box is in the way or out of reach), do not retry the same plan:
                        # go home, rescan the box and approach again, at most this many times.
                        box_rescans=2,
                        # Scan fallback: if the box or cable is not seen from home, move the TCP by
                        # these offsets from home (m, base_link, flattened [dx, dy, dz, ...]; straight
                        # moves, gripper orientation kept) and look again. Empty = home only.
                        scan_fallback_offsets=[0.0, 0.0, -0.10, -0.15, 0.0, -0.10],
                        # Grip point moved this far toward the plug tip from the detected
                        # grasp point (real USB-A: gripped 5 mm behind, at the end of the head).
                        grasp_tip_shift=0.005,
                        fsr_grip_check=False,    # read the gripper FSR after CLOSE and after the lift (configs: true)
                        fsr_grip_threshold=0,    # raw ADC a held plug must reach; 0 = log the readings only
                        fsr_settle=0.5,          # s after CLOSE before the reading is taken
                        home_wait=0.0,      # s at home, after the home move, before the scan (configs: 10)
                        port_frame_usb_a='port_usb_a', port_frame_rj45='port_rj45',
                        # Correction added to every detected/URDF port position (m, base_link
                        # x, y): measured gap from where the plug tip arrived to the opening.
                        port_offset=[0.0, 0.0],
                        # m added to the port target away from the robot base, along whichever base
                        # axis (x or y) the port is further out on (not radially).
                        port_offset_outward=0.0,
                        # Per plug type, added to the two above (the cable's close-up type decides).
                        port_offset_usb_a=[0.0, 0.0], port_offset_rj45=[0.0, 0.0],
                        port_offset_outward_usb_a=0.0, port_offset_outward_rj45=0.0,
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
                        insertion_velocity_scale=0.01,  # slow insertion
                        # Force-verified insertion (wrist force sensor). Off by default (mock
                        # backend has no force topic); on in bringup.yaml. Forces are the
                        # vertical push-back on the tool, in N above the reading at align height.
                        insertion_force_check=False,
                        insertion_stop_force=15.0,      # N: stop the descent (seated or hit something)
                        # Per plug type; 0 = insertion_stop_force (RJ45 needs more to click its latch).
                        insertion_stop_force_usb_a=0.0, insertion_stop_force_rj45=0.0,
                        insertion_contact_force=2.0,    # N: first resistance (logged: where the plug met something)
                        insertion_max_force=30.0,       # N: reported as excessive if the peak passes it
                        insertion_surface_depth=0.002,  # m: a stop this close to the opening = hit the box surface
                        insertion_seat_tolerance=0.003, # m: seated if it stops within this of insertion_depth
                        insertion_min_depth_usb_a=0.0, insertion_min_depth_rj45=0.0,
                        insertion_surface_force_usb_a=0.0, insertion_surface_force_rj45=0.0,   # N; 0 = the stop force
                        # Depth camera at the insertion (depth_reference.py): each successful insertion
                        # stores the depth reading; with insertion_depth_correct the next ones start
                        # shifted along the camera's view by the difference from that history.
                        insertion_depth_record=False, insertion_depth_correct=False,
                        insertion_depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                        insertion_depth_history='~/.ros/cablebot_insertion_depth.jsonl',
                        insertion_depth_min_samples=3, insertion_depth_max_spread=0.0015,
                        insertion_depth_max_correction=0.005,
                          # m; 0 = general rules only
                        insertion_search_fine_radius=0.004, insertion_search_coarse_step=0.001,  # configs: 2 mm, then 2 mm steps to 8 mm
                        insertion_search_extra=0.002,   # m: searched past insertion_depth for the seating stop
                        insertion_search_step=0.0015,   # m between sideways tries when the plug lands on the surface
                        insertion_search_radius=0.0045, # m: farthest sideways try from the target (0 = no search)
                        insertion_first_reach=0.010,    # m: first press goes this much past the expected seat
                        insertion_entry_travel=0.006,   # m moved after the first resistance = went in (real surface: USB-A 0.8, RJ45 latch 4.2)
                        # Dashboard choice and closed ports (targets.py). A port is closed once a plug
                        # was released into it, or when a fresh same-type cable head is seen within
                        # closed_port_distance of it; ports are told apart within port_match_distance.
                        # closed_port_clearance: ports this close to a closed one are skipped (the
                        # gripper body spans +/-60.5 mm along the port row, ~5 mm above the box top
                        # when seated; + ~10 mm half plug boot + 5 mm margin; gripper.yaml model).
                        closed_port_distance=0.01, port_match_distance=0.02, closed_port_clearance=0.075,
                        # A box showing this many ports or more takes one plug only (0 = no such rule).
                        single_use_box_ports=0,
                        # m: when the first press meets the box surface up to this much BELOW where
                        # the depth image put the box top, the box in the planning scene is lowered
                        # to that contact height, so the press can reach the real seat (0 = off).
                        insertion_surface_correct_max=0.0,
                        insertion_search_lift=0.002,    # m the tip is lifted off the surface between search presses
                        # Start each insertion where this session's earlier ones found the hole
                        # (hole minus detected port, same approach side first).
                        insertion_learn_offset=True)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.group = ReentrantCallbackGroup()
        self.sequence = Sequence()
        self.lock = threading.Lock()
        self.targets = Targets(float(self.param('closed_port_distance')), float(self.param('port_match_distance')),
                               float(self.param('closed_port_clearance')))
        self.targets_lock = threading.Lock()
        self.conflict = None   # {stage, need, message} while waiting for the operator to choose again
        self.port_detected = None   # chosen port before port_offset, for marking it closed
        self.holding = False   # a plug is in the gripper (close_gripper .. release)
        self.cancel = threading.Event()
        self.connectors = deque(maxlen=60)
        self.boxes = deque(maxlen=120)     # several port boxes may be in view at once
        self.box_candidates = []           # boxes seen at the scan, nearest the base first
        self.box_index = 0                 # the one in use (self.box)
        self.extra_scene_boxes = []        # collision objects added for the boxes not in use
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
        self.fsr = deque(maxlen=50)   # (monotonic time, raw ADC) of valid FSR telemetry
        self.fsr_open = None          # reading with the jaws open, before the grip
        self.create_subscription(GripperTelemetry, '/gripper/telemetry', self.on_fsr, 20,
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
        self.wrench_vector = deque(maxlen=1000)  # (monotonic time, (fx, fy, fz)) in the sensor frame
        self.insert_armed = False
        self.contact_armed = False
        self.contact_z = None
        self.contact_baseline = 0.0
        if self.param('contact_descent'):
            from geometry_msgs.msg import WrenchStamped
            from rclpy.qos import qos_profile_sensor_data
            self.create_subscription(WrenchStamped, self.param('wrench_topic'), self.on_wrench,
                                     qos_profile_sensor_data, callback_group=self.group)
        self.connector_type = None
        # Real UR5e: robot program state, for recovery between stage retries.
        from std_msgs.msg import Bool
        self.program_running = None   # None until the driver reports it (fake robot: never)
        self.create_subscription(Bool, '/io_and_status_controller/robot_program_running',
                                 lambda m: setattr(self, 'program_running', bool(m.data)), 10,
                                 callback_group=self.group)
        self.resend_program = self.create_client(Trigger, '/io_and_status_controller/resend_robot_program',
                                                 callback_group=self.group)
        self.safety_mode = None
        try:
            from ur_dashboard_msgs.srv import GetSafetyMode
            self.safety_mode = self.create_client(GetSafetyMode, '/dashboard_client/get_safety_mode',
                                                  callback_group=self.group)
        except ImportError:
            pass
        self.seated = None
        self.gripper = ActionClient(self, GripperCommand, '/gripper_command', callback_group=self.group)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_service(Trigger, '/mission/next', self.next, callback_group=self.group)
        self.create_service(Trigger, '/mission/reset', self.reset, callback_group=self.group)
        self.create_service(Trigger, '/mission/next_cable', self.next_cable, callback_group=self.group)
        self.create_service(Trigger, '/mission/continue', self.resume, callback_group=self.group)
        self.create_service(Trigger, '/mission/home', self.home_now, callback_group=self.group)
        self.create_service(Trigger, '/mission/stop', self.stop_mission, callback_group=self.group)
        self.create_service(SelectTarget, '/mission/select', self.select_target, callback_group=self.group)
        self.targets_pub = self.create_publisher(String, '/mission/targets', 10)
        self.create_timer(0.5, self.update_targets, callback_group=self.group)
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
            busy=self.lock.locked(), stopped=self.cancel.is_set(), choice=self.conflict,
            cable=self.sequence.cycle + 1, inserted=self.inserted_count(), all_done=self.sequence.all_done))))

    def inserted_count(self):
        with self.targets_lock:
            return sum(1 for c in self.targets.closed if c['source'] == 'inserted')

    # --- dashboard choice and closed ports (targets.py) ---------------------------------
    def publish_targets(self):
        with self.targets_lock:
            data = dict(self.targets.as_dict(), conflict=self.conflict)
        self.targets_pub.publish(String(data=json.dumps(data)))

    def update_targets(self):
        """Vision rule for closed ports, then publish. Paused while a plug is held: the camera
        then sees the carried plug over the target port before it is inserted."""
        if not self.holding:
            fresh = lambda source: [m for m in list(source) if self.fresh(m)]
            cables = [(m.connector_type, (m.connector_pose.position.x, m.connector_pose.position.y))
                      for m in fresh(self.connectors) if m.header.frame_id == self.param('frame')]
            ports = [(m.connector_type, (m.pose.position.x, m.pose.position.y))
                     for m in fresh(self.ports) if m.header.frame_id == self.param('frame')]
            with self.targets_lock:
                closed = self.targets.update_from_vision(cables, ports)
            for port_type, (x, y) in closed:
                self.get_logger().info('%s port at (%.3f, %.3f) closed: a %s cable head is on it'
                                       % (port_type, x, y, port_type))
        self.publish_targets()

    def select_target(self, request, response):
        with self.targets_lock:
            if request.clear:
                self.targets.clear_selection()
                response.success, response.message = True, 'Choice cleared'
            else:
                index = self.sequence.index
                if (self.conflict is None and STEPS.index('scan_workspace') < index < len(STEPS)):
                    response.message = ('This cycle already has its cable; choose after it completes, '
                                        'or reset the mission')
                else:
                    try:
                        self.targets.select((request.cable_x, request.cable_y), request.cable_type,
                                            (request.port_x, request.port_y), request.port_type)
                    except ValueError as ex:
                        response.message = str(ex)
                    else:
                        response.success = True
                        response.message = 'Chosen: %s cable at (%.3f, %.3f) -> port at (%.3f, %.3f)' % (
                            request.cable_type, request.cable_x, request.cable_y, request.port_x, request.port_y)
                        if self.conflict:
                            # Resume where the choice matters: back home for a new cable (not gripped
                            # yet), or the port check for the held one.
                            stage = 'home' if self.conflict['need'] == 'cable' else 'observe_ports'
                            self.sequence.index = STEPS.index(stage)
                            response.message += f'; mission continues from {stage}'
                            self.conflict = None
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().warn('Choice refused: ' + response.message)
        self.publish_targets()
        self.publish_status()
        return response

    def conflict_stop(self, stage, ex):
        """Stop without failing: the operator chooses again on the map, then the mission resumes."""
        with self.targets_lock:
            self.targets.clear_selection()
            self.conflict = dict(stage=stage, need=ex.need, message=str(ex))
        self.get_logger().warn(f'{stage}: {ex}. Waiting for a new choice on the dashboard map')
        self.publish_targets()
        return f'Choose again on the map ({stage}): {ex}'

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

    def observe(self, name, source, position_of, after_ns=0, near=None, accept=None, key=None, limit=None):
        """Average recent detections of one object. Returns (latest message, x, y).

        `near` selects the object closest to a point, `key` (of base x-y) the one it ranks
        first, otherwise the one closest to the robot base. Several frames must agree, so a
        one-frame false detection is ignored (the next-ranked object is then taken).
        With `near`, objects further than `limit` (default cable_match_distance) are never taken.
        """
        needed = max(1, int(self.param('observation_samples')))
        reference = near if near is not None else (0.0, 0.0)
        limit = float(self.param('cable_match_distance')) if limit is None else float(limit)
        end = time.monotonic() + self.param('observation_timeout')
        while time.monotonic() < end and not self.cancel.is_set():
            messages = [m for m in list(source) if self.fresh(m, after_ns) and (accept is None or accept(m))]
            distance = lambda m: math.dist(position_of(m)[:2], reference)
            rank = (lambda m: key(position_of(m)[:2])) if key else distance
            for best in sorted(messages, key=rank):
                if near is not None and distance(best) > limit:
                    break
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
        selection = self.targets.selection
        if near is None and selection:
            near = (selection['cable']['x'], selection['cable']['y'])   # the dashboard's choice
        position = lambda m: self.as_base(m.header, m.grasp_pose.position)
        known = lambda m: m.connector_type in ('usb_a', 'rj45')
        # Never a cable whose head is on a closed port (it is plugged in). A cable without a
        # recognised connector head (type unknown) only when the operator chose it on the map.
        accept = lambda m: ((not need or m.orientation_resolved) and not self.targets.cable_blocked(position(m)[:2])
                            and (known(m) or selection is not None))
        try:
            msg, x, y = self.observe('cable', self.connectors, position, after_ns, near, accept=accept)
        except RuntimeError:
            if selection is None and any(self.fresh(m, after_ns) and not known(m) for m in list(self.connectors)):
                raise RuntimeError('Cable type is unknown (no connector head recognised): choose the cable and its '
                                   'port on the dashboard map, or label the plug')
            if need:
                raise RuntimeError('No cable detection with the plug direction: the gripper is never '
                                   'lined up without it. Check the cable is fully visible on the table')
            raise
        self.cable_headless = not known(msg)
        if not known(msg):
            # Chosen by hand with a port: the pairing is taken as correct, so the cable is the port's type.
            msg.connector_type = selection['port']['type']
            self.get_logger().info(f'Chosen cable has no recognised connector head: taken as {msg.connector_type}, '
                                   'the type of the chosen port')
        if msg.header.frame_id == self.param('frame'):
            msg.grasp_pose.position.x, msg.grasp_pose.position.y = x, y
        return msg

    def scan_with_fallback(self, need_cable=True):
        """Box and cable from home; if either is missing, look again from the fallback poses.

        Keeps what was already found. The poses are offsets from the home TCP (or from where
        the scan started, without a home stage), reached by straight moves."""
        flat = [float(v) for v in self.param('scan_fallback_offsets')]
        offsets = [None] + [tuple(flat[i:i + 3]) for i in range(0, len(flat) - len(flat) % 3, 3)]
        reference = getattr(self, 'scan_reference', None)
        if reference is None:
            try:
                reference = self.scan_reference = self.tcp_now()
            except RuntimeError:
                offsets = [None]   # no TCP transform (pure mock): home view only
        box = cable = None
        problem = None
        for offset in offsets:
            if self.cancel.is_set():
                break
            if offset is not None:
                (x, y, z), q = reference
                target = self.stamped(make_pose((x + offset[0], y + offset[1], z + offset[2]), q))
                self.get_logger().warn('Scan: %s; looking again from home %+.2f, %+.2f, %+.2f m'
                                       % (problem, *offset))
                try:
                    self.move_to(target, cartesian=True)
                except RuntimeError as ex:
                    problem = f'cannot reach that scan pose ({ex})'
                    continue
                time.sleep(0.5)
            after = self.get_clock().now().nanoseconds
            try:
                if box is None:
                    self.choose_box(self.observe_boxes(after))
                    box = self.box
                if cable is None and need_cable:
                    cable = self.observe_cable(after)
                return cable
            except RuntimeError as ex:
                problem = str(ex)
        raise RuntimeError(problem or 'scan stopped')

    def scan_for_cable(self):
        """scan_with_fallback, plus the end of a run of cables: from the second cable on, no
        pickable cable means all are in; and no free port of the cable's type ends it before the
        pick (only judged from ports the camera sees now: none seen = not known)."""
        try:
            msg = self.scan_with_fallback()
        except RuntimeError as ex:
            if self.sequence.cycle > 0 and ('No fresh, confident cable' in str(ex) or 'No cable detection' in str(ex)):
                raise NothingLeft('no cable left to pick') from ex
            raise
        if self.targets.selection is None and self.param('port_source') != 'urdf':
            position = lambda m: (m.pose.position.x, m.pose.position.y)
            seen = [position(m) for m in list(self.ports) if self.fresh(m)
                    and m.header.frame_id == self.param('frame') and m.connector_type == msg.connector_type]
            with self.targets_lock:
                if seen and not any(self.targets.available(p) for p in seen):
                    raise NothingLeft(f'no free {msg.connector_type} port for the {msg.connector_type} cable')
        return msg

    def end_of_cables(self, reason):
        """Nothing left: back home (the scan may have moved to a fallback pose) and finish."""
        if self.param('start_home'):
            self.call(self.named, MoveToNamed.Request(name='home', execute=True))
        self.sequence.finish()
        self.publish_status()
        message = f'complete: all cables done ({reason}; {self.inserted_count()} inserted)'
        self.get_logger().info(message)
        return message

    def observe_box(self, after_ns=0, near=None):
        """One port box: the one at `near` (x, y), else the one nearest the robot base."""
        msg, x, y = self.observe('port box', self.boxes, lambda m: (m.pose.position.x, m.pose.position.y), after_ns,
                                 near=near)
        msg.pose.position.x, msg.pose.position.y = x, y
        return msg

    def observe_boxes(self, after_ns=0):
        """Every port box in view, nearest the robot base first (the shortest reach).

        Detections within 5 cm of each other are one box; each box needs observation_samples
        of them. Once one box qualifies, a box still collecting samples gets 1.5 s more."""
        needed = max(1, int(self.param('observation_samples')))
        end = time.monotonic() + self.param('observation_timeout')
        settle = None
        position = lambda m: (m.pose.position.x, m.pose.position.y)
        while time.monotonic() < end and not self.cancel.is_set():
            clusters = []
            for m in [m for m in list(self.boxes) if self.fresh(m, after_ns)]:
                for cluster in clusters:
                    if math.dist(position(m), position(cluster[0])) <= 0.05:
                        cluster.append(m)
                        break
                else:
                    clusters.append([m])
            good = [c for c in clusters if len(c) >= needed]
            if good:
                settle = settle or time.monotonic() + 1.5
                if len(good) == len(clusters) or time.monotonic() > settle:
                    boxes = []
                    for cluster in good:
                        msg = copy.deepcopy(cluster[-1])
                        msg.pose.position.x = statistics.median(m.pose.position.x for m in cluster)
                        msg.pose.position.y = statistics.median(m.pose.position.y for m in cluster)
                        boxes.append(msg)
                    return sorted(boxes, key=lambda b: math.hypot(*position(b)))
            time.sleep(0.02)
        raise RuntimeError('No fresh, confident port box observation')

    def choose_box(self, boxes, index=0):
        """Use boxes[index] for the insertion; every other box becomes an obstacle."""
        self.box_candidates, self.box_index = list(boxes), index
        self.box = self.box_candidates[index]
        if len(boxes) > 1:
            self.get_logger().info('%d port boxes in view; using box %d of them (nearest the base first): %s' % (
                len(boxes), index + 1, ', '.join('(%.3f, %.3f)' % (b.pose.position.x, b.pose.position.y) for b in boxes)))
        self.update_scene(self.box)

    def on_box(self, msg, box=None):
        """True when a detection (or an (x, y) point) lies on the top of `box` (default: the box in use)."""
        box = box if box is not None else self.box
        if box is None:
            return True
        b, q = box.pose.position, box.pose.orientation
        yaw = 2*math.atan2(q.z, q.w)
        x, y = (msg.pose.position.x, msg.pose.position.y) if hasattr(msg, 'pose') else msg
        dx, dy = x - b.x, y - b.y
        along, across = dx*math.cos(yaw) + dy*math.sin(yaw), -dx*math.sin(yaw) + dy*math.cos(yaw)
        return abs(along) <= box.length/2 + 0.03 and abs(across) <= box.width/2 + 0.03

    def port_type_at(self, xy, after_ns=0):
        """The label most detections give the port at xy (within port_match_distance), or None.

        YOLO now and then labels a port as the other type for a few frames; the port is what
        most frames call it."""
        radius = float(self.param('port_match_distance'))
        votes = {}
        for m in list(self.ports):
            if (self.fresh(m, after_ns) and m.header.frame_id == self.param('frame')
                    and math.dist((m.pose.position.x, m.pose.position.y), xy) <= radius):
                votes[m.connector_type] = votes.get(m.connector_type, 0) + 1
        return max(votes, key=votes.get) if votes else None

    def remember_scan_ports(self, after_ns=0):
        """Ports seen at the scan, as (x, y, majority type): used to pick the box for the cable."""
        sites = []
        for m in list(self.ports):
            if not self.fresh(m, after_ns) or m.header.frame_id != self.param('frame'):
                continue
            xy = (m.pose.position.x, m.pose.position.y)
            if any(math.dist(xy, site[:2]) <= float(self.param('port_match_distance')) for site in sites):
                continue
            kind = self.port_type_at(xy, after_ns)
            if kind:
                sites.append((xy[0], xy[1], kind))
        self.scan_ports = sites
        self.remember_ports(sites)

    def remember_ports(self, sites, trusted=False):
        """Session memory of ports as (x, y, type): from the scans and, trusted, from the box
        close-ups. A port that the home view misses (at the image edge, hidden by a plugged
        cable) is still known from an earlier look. Cleared by Reset all."""
        known = getattr(self, 'known_ports', [])
        radius = float(self.param('port_match_distance'))
        for x, y, kind in sites:
            near = [k for k, site in enumerate(known) if math.dist((x, y), site[:2]) <= radius]
            if not near:
                known.append((x, y, kind, trusted))
            elif trusted or not known[near[0]][3]:
                known[near[0]] = (x, y, kind, trusted or known[near[0]][3])
        self.known_ports = known

    def retire_box(self):
        """After an insertion: a box with single_use_box_ports or more ports (the row of RJ45
        ports) is used only once. Its other ports are closed (source 'box used'), so the next
        cables go to another box; Reset all opens them again."""
        least = int(self.param('single_use_box_ports'))
        if least <= 0 or self.box is None:
            return
        radius = float(self.param('port_match_distance'))
        sites = []
        seen = [(x, y, kind) for x, y, kind in getattr(self, 'scan_ports', [])]
        seen += [(m.pose.position.x, m.pose.position.y, m.connector_type) for m in list(self.ports)
                 if self.fresh(m) and m.header.frame_id == self.param('frame')]
        for x, y, kind in seen:
            if self.on_box((x, y)) and not any(math.dist((x, y), s[:2]) <= radius for s in sites):
                sites.append((x, y, kind))
        if len(sites) < least:
            return
        with self.targets_lock:
            closed = [s for s in sites if self.targets.mark_closed(s[:2], s[2], 'box used')]
        b = self.box.pose.position
        self.get_logger().info('Port box at (%.3f, %.3f) has %d ports: used once, its other %d port(s) are closed '
                               'until Reset all' % (b.x, b.y, len(sites), len(closed)))

    def go_home(self):
        """Open the gripper (nothing is carried home), then move to the named home pose. Not used
        for the rescans, which go home with the plug still held."""
        try:
            self.grip(self.param('open_width'))
        except Exception as ex:
            if self.cancel.is_set():
                raise
            self.get_logger().warn(f'Gripper not opened before going home: {ex}')
        self.holding = False
        self.call(self.named, MoveToNamed.Request(name='home', execute=True))

    def home_now(self, request, response):
        """/mission/home: open the gripper and go home now, outside the stages. A cable in
        progress is abandoned (as Continue does): the next run starts again from home and the
        scan; filled ports are kept."""
        if not self.lock.acquire(blocking=False):
            response.message = 'Mission busy: press Stop first and wait for the stage to end'
            return response
        try:
            self.cancel.clear()
            if self.stop_future is not None:
                self.wait(self.stop_future, self.param('operation_timeout'))
                self.stop_future = None
            if self.rearm.service_is_ready():
                self.call(self.rearm, Trigger.Request())
            for client in (self.table_contact, self.payload, self.contact):
                if client.service_is_ready():
                    self.call(client, SetBool.Request(data=False))
            self.go_home()
            abandoned = self.sequence.failed or 0 < self.sequence.index < len(STEPS)
            if abandoned:
                self.sequence.resume()
                self.forget_cable()
                with self.targets_lock:
                    self.targets.clear_selection()
                    self.conflict = None
                self.publish_targets()
            response.success = True
            response.message = 'At home, gripper open' + (
                f'; the cable in progress was abandoned, next={self.sequence.next_step}' if abandoned else '')
            self.get_logger().info(response.message)
        except Exception as ex:
            response.message = f'Home failed: {ex}'
        finally:
            self.lock.release()
            self.publish_status()
        return response

    def box_rejected(self, box):
        """True for a box whose close-up showed no open port for this cable."""
        return any(math.dist((box.pose.position.x, box.pose.position.y), xy) <= 0.05
                   for xy in getattr(self, 'rejected_boxes', []))

    def box_for_cable(self):
        """With several boxes in view: use the one that has the chosen port, else the nearest
        one with an open port of the cable's type (from the scan). One box, or none matching: no change.
        Boxes whose close-up showed no right port are skipped. Returns True when a box matched."""
        selection = self.targets.selection
        # This scan's ports plus those remembered from earlier scans and close-ups.
        sites = [site[:3] for site in getattr(self, 'known_ports', [])] or getattr(self, 'scan_ports', [])
        wanted = None
        if len(self.box_candidates) < 2 and not getattr(self, 'rejected_boxes', []):
            return True
        for index, box in enumerate(self.box_candidates):   # nearest the base first
            if self.box_rejected(box):
                continue
            if selection and not getattr(self, 'rejected_boxes', []):
                match = self.on_box((selection['port']['x'], selection['port']['y']), box)
            else:
                # An open port of the cable's type: not filled, and not too close to a filled one.
                match = any(kind == self.connector_type and self.on_box((x, y), box)
                            and self.targets.available((x, y)) for x, y, kind in sites)
            if match:
                wanted = index
                break
        if wanted is None:
            self.get_logger().warn('No %s seen so far on any of the %d port boxes; keeping box %d (nearest)' % (
                'chosen port' if selection else 'open ' + self.connector_type + ' port', len(self.box_candidates), self.box_index + 1))
        elif wanted != self.box_index:
            self.get_logger().info('Using port box %d: it has the %s' % (
                wanted + 1, 'chosen port' if selection else 'open ' + self.connector_type + ' port'))
            self.choose_box(self.box_candidates, wanted)
        return wanted is not None

    def rescan_for_port(self, stage, reason, report=None):
        """Plug in hand above a box without a right port: remember that, go home, scan again
        and go to the nearest other box with an open port of the cable's type."""
        done = getattr(self, 'rescans_done', 0)
        limit = max(0, int(self.param('box_rescans')))
        if done >= limit:
            raise RuntimeError(f'{reason}; no right port found after {done} rescans from home')
        self.rescans_done = done + 1
        if self.box is not None:
            self.rejected_boxes = getattr(self, 'rejected_boxes', []) + [
                (self.box.pose.position.x, self.box.pose.position.y)]
        text = f'{reason}; home and scan for the nearest {self.connector_type} port ({done + 1}/{limit})'
        self.get_logger().warn(text)
        if report:
            report(text)
        self.call(self.named, MoveToNamed.Request(name='home', execute=True))
        end = time.monotonic() + float(self.param('home_wait'))
        while time.monotonic() < end:
            if self.cancel.is_set():
                raise RuntimeError('Stopped while waiting at home for the port rescan')
            time.sleep(0.1)
        after = self.get_clock().now().nanoseconds
        self.scan_with_fallback(need_cable=False)
        time.sleep(1.0)   # a few more frames of port labels
        self.remember_scan_ports(after)
        if not self.box_for_cable() or self.box_rejected(self.box):
            raise RuntimeError(f'{reason}; the rescan from home shows no other port box with an open '
                               f'{self.connector_type} port')
        self.port = None
        self.sequence.index = STEPS.index('move_fixture')
        self.publish_status()
        return f'{stage}: wrong ports on that box; rescanned from home; next={self.sequence.next_step}'

    def as_base(self, header, point):
        """Point in the mission frame. Detections normally arrive in it already."""
        if header.frame_id == self.param('frame'):
            return (point.x, point.y, point.z)
        t = self.tf.lookup_transform(self.param('frame'), header.frame_id, rclpy.time.Time.from_msg(header.stamp))
        r, tr = t.transform.rotation, t.transform.translation
        v = q_rotate((r.x, r.y, r.z, r.w), (point.x, point.y, point.z))
        return (v[0] + tr.x, v[1] + tr.y, v[2] + tr.z)

    def update_scene(self, box):
        """Move the port box collision objects to where the D435 sees the box in use, and
        add the other boxes in view as plain obstacles (port_box_2, ...)."""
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
        others = [b for k, b in enumerate(self.box_candidates) if k != self.box_index]
        names = ['port_box_%d' % (k + 2) for k in range(len(others))]
        for name, other in zip(names, others):
            op, oo = other.pose.position, other.pose.orientation
            obj = CollisionObject(id=name, operation=CollisionObject.ADD)
            obj.header.frame_id = self.param('frame')
            # 2 cm wider and longer than measured: seen from the side, a box reads a little small.
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[
                float(other.length) + 0.02, float(other.width) + 0.02, float(op.z)])]
            obj.primitive_poses = [make_pose((op.x, op.y, op.z/2), q_normalise((oo.x, oo.y, oo.z, oo.w)))]
            scene.world.collision_objects.append(obj)
        for name in self.extra_scene_boxes:
            if name not in names:
                scene.world.collision_objects.append(CollisionObject(id=name, operation=CollisionObject.REMOVE))
        self.extra_scene_boxes = names
        result = self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)), self.param('operation_timeout'))
        if not result.success:
            raise RuntimeError('MoveIt rejected the detected port box')
        self.get_logger().info('Port box at (%.3f, %.3f), top %.3f, yaw %.1f deg' % (
            p.x, p.y, top, math.degrees(2*math.atan2(q[2], q[3]))))

    def move_to(self, pose, cartesian=False, follow_up=None, velocity_scale=0.0, execute=True):
        if cartesian:
            try:
                here, _ = self.tcp_now()
                p = pose.pose.position
                if math.dist(here, (p.x, p.y, p.z)) < 0.0005:
                    return   # already there (e.g. staging = pre-insert pose)
            except RuntimeError:
                pass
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
        """The port to use, from the close-up of the box: its labels are the truth (nearer and
        sharper than the scan from home), each port being what most close-up frames call it.

        A port chosen on the map is used whatever it is labelled (a manual choice is taken as
        correct). Without a choice: the leftmost open port of the cable's type; none on this
        box although ports are seen: WrongPorts."""
        position = lambda m: (m.pose.position.x, m.pose.position.y)
        kind = self.connector_type
        right = lambda m: (m.connector_type == kind and self.on_box(m) and self.targets.available(position(m))
                           and self.port_type_at(position(m), after_ns) == kind)
        selection = self.targets.selection
        found = None
        if selection:
            # Chosen on the map: that port, whatever the vision labels it (the operator's
            # pairing is taken as correct). Only a filled or crowded port stops it.
            # Only a port within chosen_port_distance of the chosen point: with the wider cable
            # limit a neighbouring port (24 mm pitch) that reached its agreeing frames first was
            # taken instead (2026-11-27: a port 52 mm from the chosen one).
            chosen = (selection['port']['x'], selection['port']['y'])
            reach = float(self.param('chosen_port_distance'))
            try:
                found = self.observe('chosen port', self.ports, position, after_ns, near=chosen, limit=reach)
            except RuntimeError:
                if self.cancel.is_set():
                    raise
                seen = sorted({(round(position(m)[0], 2), round(position(m)[1], 2)) for m in list(self.ports)
                               if self.fresh(m, after_ns)})
                raise RuntimeError('The close-up does not show the chosen port at (%.3f, %.3f) (no port within %.0f mm '
                                   'in enough frames; ports seen near: %s)' % (
                                       chosen[0], chosen[1], 1000*reach,
                                       ', '.join('(%.2f, %.2f)' % s for s in seen) or 'none'))
            _, x, y = found
            if self.targets.is_closed((x, y)):
                raise ChoiceConflict('the chosen port is already closed', 'port')
            if self.targets.too_close((x, y)):
                raise ChoiceConflict('the chosen port is too close to a filled port', 'port')
            seen = self.port_type_at((x, y), after_ns)
            if seen != kind:
                self.get_logger().warn(f'Chosen port is labelled {seen}, the cable {kind}: using the chosen port anyway')
        if found is None:
            try:
                found = self.observe('free %s port' % kind, self.ports, position, after_ns, accept=right, key=leftmost_key)
            except RuntimeError:
                if self.cancel.is_set():
                    raise
                others = {self.port_type_at(position(m), after_ns) for m in list(self.ports)
                          if self.fresh(m, after_ns) and self.on_box(m)} - {None}
                if others:
                    raise WrongPorts('the close-up of port box %d shows no open %s port (it shows: %s)' % (
                        self.box_index + 1, kind, ', '.join(sorted(others))))
                raise
        msg, x, y = found
        self.port_detected = ((x, y), msg.connector_type)
        # Every port this close-up shows on the box, with its close-up label: remembered.
        seen = []
        for m in list(self.ports):
            if self.fresh(m, after_ns) and m.header.frame_id == self.param('frame') and self.on_box(m):
                site = position(m)
                kind_here = self.port_type_at(site, after_ns)
                if kind_here and not any(math.dist(site, other[:2]) <= float(self.param('port_match_distance')) for other in seen):
                    seen.append((site[0], site[1], kind_here))
        self.remember_ports(seen, trusted=True)
        o = msg.pose.orientation
        return (x, y, msg.pose.position.z), q_normalise((o.x, o.y, o.z, o.w))

    def set_port_target(self, detected, q):
        """Insertion target = the detected port + port_offset + port_offset_outward, each the
        general value plus the one for this plug type (port_offset_<type>, port_offset_outward_<type>)."""
        self.port_raw = (tuple(float(v) for v in detected), q)
        dx, dy = (float(v) for v in self.param('port_offset'))
        x, y, z = self.port_raw[0]
        outward = float(self.param('port_offset_outward'))
        if self.connector_type in ('usb_a', 'rj45'):
            ex, ey = (float(v) for v in self.param('port_offset_' + self.connector_type))
            dx, dy = dx + ex, dy + ey
            outward += float(self.param('port_offset_outward_' + self.connector_type))
        if abs(x) >= abs(y):
            dx += math.copysign(outward, x)
        else:
            dy += math.copysign(outward, y)
        self.port = ((x + dx, y + dy, z), q)
        self.get_logger().info('%s port at (%.4f, %.4f, %.3f), insertion target (%.4f, %.4f): %s offsets %+.1f, %+.1f mm '
                               '(incl. %.1f mm outward along %s)' % (
                                   self.connector_type, x, y, z, x + dx, y + dy, self.connector_type, 1000*dx, 1000*dy,
                                   1000*outward, 'x' if abs(x) >= abs(y) else 'y'))

    def refine_port(self):
        """A second look with the D435 straight above the chosen port.

        From above the box centre a port is seen at an angle, so an error in its depth (the
        opening is a hole) or in the box height shifts it sideways; from straight above it
        does not. Only x and y are replaced; height and direction stay from the box view. Any
        problem here keeps the first estimate: this stage never fails the mission."""
        raw = getattr(self, 'port_raw', None)
        if not self.param('port_refine') or self.param('port_source') == 'urdf' or raw is None or self.box is None:
            return
        (x0, y0, z0), q = raw
        try:
            height = float(self.param('port_refine_height'))
            self.move_to(self.above_box_pose(point=(x0, y0), view_height=height if height > 0.0 else None),
                         cartesian=True)
            time.sleep(0.4)
            after = self.get_clock().now().nanoseconds
            # The port nearest the first estimate, whatever it is labelled now.
            msg, x, y = self.observe('port from straight above', self.ports,
                                     lambda m: (m.pose.position.x, m.pose.position.y), after, near=(x0, y0),
                                     limit=self.param('port_refine_max'))
        except RuntimeError as ex:
            if self.cancel.is_set():
                raise
            self.get_logger().warn(f'Port not refined from above ({ex}); keeping the box-view position')
            return
        moved = math.dist((x, y), (x0, y0))
        if moved > float(self.param('port_refine_max')):
            self.get_logger().warn('From straight above the nearest port is %.1f mm from the box-view position '
                                   '(limit %.1f): not used' % (1000*moved, 1000*self.param('port_refine_max')))
            return
        self.get_logger().info('Port from straight above: (%.4f, %.4f), %+.1f, %+.1f mm from the box view'
                               % (x, y, 1000*(x - x0), 1000*(y - y0)))
        if self.port_detected:
            self.port_detected = ((x, y), self.port_detected[1])
        self.set_port_target((x, y, z0), q)

    def tcp_at_port(self, tip_height, q=None, shift=(0.0, 0.0)):
        """TCP pose with the plug tip tip_height above the port opening (shift: m in base x, y).

        The grip is grasp_tip_shift closer to the tip than plug_tip_offset says."""
        xyz, port_q = self.port
        xyz = (xyz[0] + shift[0], xyz[1] + shift[1], xyz[2])
        tip = self.param('plug_tip_offset') - self.param('grasp_tip_shift')
        pose = port_tcp_pose(xyz, q or port_q, self.param('port_grasp_rpy'), tip, tip_height)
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

    def staging_above_port(self, q=None, clearance=None):
        """Insertion-oriented TCP pose straight above the port, and the pre-insert pose."""
        pre = self.tcp_at_port(self.param('pre_insert_height'), q)
        staging = copy.deepcopy(pre)
        if clearance is None:
            clearance = getattr(self, 'used_clearance', self.param('staging_clearance'))
        staging.pose.position.z = pre.pose.position.z + clearance
        return staging, pre

    def tcp_now(self):
        try:
            t = self.tf.lookup_transform(self.param('frame'), self.param('tcp_frame'), rclpy.time.Time())
        except Exception as ex:
            raise RuntimeError(f'No TCP transform: {ex}')
        tr, r = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), q_normalise((r.x, r.y, r.z, r.w))

    def tcp_fresh(self, max_age=0.3, wait=3.0):
        """TCP position from a transform no older than max_age (s), waiting up to `wait` for
        one. Under heavy CPU load this node's TF lags by seconds: on 2026-11-27 a press was
        planned from the pose of 3 s earlier (100 mm higher) and moved up instead of down."""
        end = time.monotonic() + wait
        age = float('inf')
        while True:
            try:
                t = self.tf.lookup_transform(self.param('frame'), self.param('tcp_frame'), rclpy.time.Time())
                age = (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds*1e-9
                if age <= max_age:
                    tr = t.transform.translation
                    return (tr.x, tr.y, tr.z)
            except Exception:
                pass
            if time.monotonic() > end or self.cancel.is_set():
                raise RuntimeError('TCP position is %.1f s old (computer overloaded?): not pressing on a stale reading' % age)
            time.sleep(0.05)

    def above_box_pose(self, point=None, view_height=None):
        """Waypoint 2: gripper orientation unchanged, D435 centred above the port box (or above
        `point`, an (x, y) on its top, at view_height above the top)."""
        p = self.box.pose.position
        if point is not None:
            p = type(p)(x=float(point[0]), y=float(point[1]), z=p.z)
        try:
            tcp, q = self.tcp_now()
            t = self.tf.lookup_transform(self.param('frame'), self.param('camera_frame'), rclpy.time.Time())
            camera = t.transform.translation
            offset = (camera.x - tcp[0], camera.y - tcp[1], camera.z - tcp[2])
        except Exception:
            # No robot model publishing TF (the pure mock backend).
            offset, q = (0.0, 0.0, 0.0), tuple(self.param('tool_quaternion'))
        height = p.z + (view_height if view_height else self.param('port_view_height'))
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
                result = self.call(self.gripper_control, GripperControl.Request(command=command))
                if command == 'CLOSE' and result.reason:
                    self.get_logger().info('Gripper: ' + result.reason)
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

    def on_fsr(self, msg):
        if msg.valid and msg.fsr_enabled:
            self.fsr.append((time.monotonic(), int(msg.force_raw_adc)))

    def fsr_reading(self, window=0.4):
        """Median raw FSR ADC over `window` s from now, or None without valid telemetry."""
        start = time.monotonic()
        while time.monotonic() - start < window + 1.0 and not self.cancel.is_set():
            values = [v for t, v in list(self.fsr) if t >= start]
            if values and time.monotonic() - start >= window:
                return int(statistics.median(values))
            time.sleep(0.02)
        return None

    def check_grip(self, when):
        """FSR evidence that a plug is between the jaws. Raw ADC only, not a force.

        With fsr_grip_threshold 0 the reading is only logged (to choose the threshold)."""
        if not self.param('fsr_grip_check'):
            return
        threshold = int(self.param('fsr_grip_threshold'))
        value = self.fsr_reading()
        opened = 'unknown' if self.fsr_open is None else str(self.fsr_open)
        if value is None:
            if threshold > 0:
                raise RuntimeError(f'No valid FSR reading {when}: cannot confirm the grip')
            self.get_logger().warn(f'FSR {when}: no valid reading (not checked)')
            return
        if threshold <= 0:
            self.get_logger().info(f'FSR {when}: {value} raw ADC (jaws open: {opened}); '
                                   'fsr_grip_threshold 0, not checked')
        elif value < threshold:
            raise RuntimeError(f'FSR {when}: {value} raw ADC, below the grip threshold {threshold} '
                               f'(jaws open: {opened}): no plug in the gripper')
        else:
            self.get_logger().info(f'FSR {when}: {value} raw ADC, plug held (threshold {threshold}, '
                                   f'jaws open: {opened})')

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

    def grasp_in_base(self, msg, reference=None):
        """Grasp pose in base_link, moved grasp_tip_shift toward the plug tip.

        reference: an earlier grasp orientation; if this one points the plug tip the other way
        (more than 90 deg apart), it is turned 180 deg to match (same axis, same tip end)."""
        pose = self.grasp_pose_in_base(msg)
        o = pose.pose.orientation
        if reference is not None:
            tip_of = lambda q: q_rotate(q_normalise(q), (-1.0, 0.0, 0.0))
            new, old = tip_of((o.x, o.y, o.z, o.w)), tip_of(reference)
            if new[0]*old[0] + new[1]*old[1] < 0.0:
                o.x, o.y, o.z, o.w = q_normalise(q_multiply((0.0, 0.0, 1.0, 0.0), (o.x, o.y, o.z, o.w)))
                self.get_logger().warn('Close-up direction pointed the plug tip the other way than the scan; '
                                       'kept the scan\'s tip end')
        shift = float(self.param('grasp_tip_shift'))
        if shift:
            o = pose.pose.orientation
            tip = q_rotate(q_normalise((o.x, o.y, o.z, o.w)), (-1.0, 0.0, 0.0))  # plug tip along -TCP x
            length = math.hypot(tip[0], tip[1])
            if length > 0.5:
                pose.pose.position.x += shift*tip[0]/length
                pose.pose.position.y += shift*tip[1]/length
        return pose

    def grasp_pose_in_base(self, msg):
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
        f = msg.wrench.force
        fz = float(f.z)
        if not all(math.isfinite(v) for v in (f.x, f.y, fz)):
            return  # e.g. fake hardware's broadcaster, or the driver before it is connected
        now = time.monotonic()
        self.wrench.append((now, fz))
        self.wrench_vector.append((now, (float(f.x), float(f.y), fz)))
        if self.insert_armed:
            self.monitor_insertion((float(f.x), float(f.y), fz))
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

    def vertical_force(self, f):
        """Upward force on the tool in base_link (N); sensor frame = tool0 (bare-flange TCP)."""
        return q_rotate(self.insert_q, f)[2]

    def stop_force(self):
        """Insertion stop force (N) for the held plug type."""
        name = 'insertion_stop_force_' + str(self.connector_type)
        try:
            specific = float(self.param(name))
        except Exception:
            specific = 0.0
        return specific if specific > 0.0 else float(self.param('insertion_stop_force'))

    def surface_force(self):
        """Stop force while the plug has not gone into an opening yet (N); 0 = the stop force."""
        try:
            value = float(self.param('insertion_surface_force_' + str(self.connector_type)))
        except Exception:
            value = 0.0
        return value if value > 0.0 else self.stop_force()

    def monitor_insertion(self, f):
        push = self.vertical_force(f) - self.insert_baseline
        self.insert_peak = max(self.insert_peak, push)
        if self.insert_stop is not None:
            return
        try:
            depth = self.insert_opening - self.tcp_now()[0][2]
        except RuntimeError:
            depth = float('nan')
        if self.insert_first is None and push > float(self.param('insertion_contact_force')):
            self.insert_first = depth
        # On a solid surface (a missed port) the push only bends the gripper: stop at the lower
        # surface force until the plug has moved insertion_entry_travel past the first
        # resistance, i.e. is in an opening; the full stop force (seating, latch) applies from there.
        limit = self.stop_force()
        inside = (self.insert_first is not None and math.isfinite(depth) and math.isfinite(self.insert_first)
                  and depth - self.insert_first >= float(self.param('insertion_entry_travel')))
        if not inside:
            limit = min(limit, self.surface_force())
        if push > limit:
            self.insert_stop = depth
            self.stop.call_async(Trigger.Request())

    def insertion_baseline(self):
        time.sleep(0.3)
        end = time.monotonic() + 2.0
        while True:
            recent = [self.vertical_force(f) for t, f in list(self.wrench_vector) if time.monotonic() - t < 0.4]
            if len(recent) >= 5:
                return statistics.median(recent)
            if time.monotonic() > end:
                raise RuntimeError('No force readings on %s: insertion cannot be verified' % self.param('wrench_topic'))
            time.sleep(0.05)

    def probe(self, shift, bottom, start_depth=None):
        """One force-monitored descent to `bottom` (m below the opening) at a sideways shift.

        Optionally first moves (straight, same height) to the tip at start_depth below the
        opening. Returns (stop depth or None, first resistance depth, peak force).
        """
        speed = self.param('insertion_velocity_scale')
        if start_depth is not None:
            self.move_to(self.tcp_at_port(-start_depth, shift=shift), cartesian=True)  # not force-monitored
        self.insert_baseline = self.insertion_baseline()
        self.insert_first, self.insert_stop, self.insert_peak = None, None, 0.0
        # Only as deep as the collision model allows (finger boxes are not measured): a partial
        # Cartesian path is not executed, so shorten the press to its collision-free part.
        start = self.insert_opening - self.tcp_fresh()[2]
        wanted = bottom
        while True:
            try:
                self.move_to(self.tcp_at_port(-bottom, shift=shift), cartesian=True, velocity_scale=speed,
                             execute=False)
                break
            except RuntimeError as ex:
                # Incomplete: collision-free up to that fraction. Leaving the line: the planner
                # swerves around a collision on it. Step back 1 mm at a time (plan-only).
                found = re.search(r'Cartesian path incomplete \(([0-9.]+)\)', str(ex))
                if (not found and 'leaves the straight line' not in str(ex)) or bottom - start < 0.003:
                    raise
                limit = start + float(found.group(1))*(bottom - start) - 0.0005 if found else bottom
                bottom = min(limit, bottom - 0.001)
        # The step-back above lands up to about 2 mm short (the planner reports the free part of
        # a line in 2 mm steps): creep back toward the wanted depth, plan-only, while it stays
        # collision-free. Nothing is loosened; this only finds the real limit of the same model.
        for _ in range(6):
            deeper = min(wanted, bottom + 0.0004)
            if deeper <= bottom + 1e-5:
                break
            try:
                self.move_to(self.tcp_at_port(-deeper, shift=shift), cartesian=True, velocity_scale=speed,
                             execute=False)
            except RuntimeError:
                break
            bottom = deeper
        if bottom < wanted - 1e-4:
            self.get_logger().info('Press limited to %.1f mm below the opening by the collision model'
                                   % (1000*bottom))
        if bottom <= start + 0.0005:
            # Never "press" upward: the collision model allows no descent from here.
            raise RuntimeError('No collision-free descent from %.1f mm (limit %.1f mm below the opening): not pressing'
                               % (1000*start, 1000*bottom))
        self.insert_bottom = bottom
        self.insert_armed = True
        try:
            self.move_to(self.tcp_at_port(-bottom, shift=shift), cartesian=True, velocity_scale=speed)
        except RuntimeError:
            if self.insert_stop is None:
                raise
        finally:
            time.sleep(0.2)   # let the peak after the stop be seen
            self.insert_armed = False
        if self.insert_stop is not None:
            self.call(self.rearm, Trigger.Request())
        return self.insert_stop, self.insert_first, self.insert_peak

    def search_points(self):
        """Sideways shifts (m, base x/y) for the port search, nearest first: a fine grid
        (insertion_search_step) out to insertion_search_fine_radius, then a coarser one
        (insertion_search_coarse_step) out to insertion_search_radius, so a wide area is
        covered without pressing at every millimetre."""
        step, radius = self.param('insertion_search_step'), self.param('insertion_search_radius')
        if step <= 0.0 or radius <= 0.0:
            return []
        coarse = max(step, float(self.param('insertion_search_coarse_step')))
        fine_radius = min(radius, max(0.0, float(self.param('insertion_search_fine_radius'))))
        def grid(spacing, inner, outer):
            n = int(outer/spacing + 1e-9)
            return [(i*spacing, j*spacing) for i in range(-n, n + 1) for j in range(-n, n + 1)
                    if inner + 1e-9 < math.hypot(i*spacing, j*spacing) <= outer + 1e-9]
        points = grid(step, 0.0, fine_radius) + grid(coarse, fine_radius, radius)
        return sorted(points, key=lambda p: (math.hypot(*p), math.atan2(p[1], p[0])))

    def force_insert(self):
        """Slow descent into the port, verified only by the wrist force sensor.

        Stops when the push-back passes insertion_stop_force. Seated = stopped about
        insertion_depth deeper than where the plug meets the box surface. A stop near the
        opening is the plug on the box surface: lift 2 mm, shift sideways on a small grid
        (insertion_search_step / _radius) and press again, until the plug drops in. A stop
        partway in the seat window is also searched. No resistance at all, or no
        hole in the search area, lifts the plug out and fails.
        """
        opening = self.tcp_at_port(0.0).pose.position.z   # TCP z with the tip at the opening
        try:
            r = self.tf.lookup_transform(self.param('frame'), 'tool0', rclpy.time.Time()).transform.rotation
        except Exception as ex:
            raise RuntimeError(f'No tool0 transform for the force check: {ex}')
        self.insert_q = q_normalise((r.x, r.y, r.z, r.w))
        self.insert_opening = opening
        self.get_logger().info('%s insertion: stop force %.0f N (%.0f N until the plug is in an opening)' % (
            self.connector_type, self.stop_force(), self.surface_force()))
        depth, tolerance = self.param('insertion_depth'), self.param('insertion_seat_tolerance')
        mm = lambda v: 1000.0*v if v is not None and math.isfinite(v) else float('nan')
        learned = self.learned_start()
        learned = self.depth_start_shift(learned)
        extra = self.param('insertion_search_extra')
        # From align height (with a learned shift, first across at that height), down past the
        # expected seat by insertion_first_reach: the real tip height is not measured.
        reach = depth + extra + self.param('insertion_first_reach')
        stop, first, peak = self.probe(learned, reach,
                                       None if learned == (0.0, 0.0) else -self.param('align_height'))
        entry = self.param('insertion_entry_travel')
        # Per plug type: the least depth that counts as inserted (RJ45: its latch only holds
        # when the plug is fully home). 0 = the general rules only.
        try:
            least = max(0.0, float(self.param('insertion_min_depth_' + str(self.connector_type))))
        except Exception:
            least = 0.0
        entry = max(entry, least)
        detail = lambda: 'peak %.1f N, first resistance at %s mm' % (
            self.insert_peak, '%.1f' % mm(self.insert_first) if self.insert_first is not None else 'none')
        problem = None
        if stop is None:
            if first is not None and self.insert_bottom - first >= entry:
                # Went in past the first resistance but the press was cut short by the model.
                self.finish_insert(learned, 'moved %.1f mm after the first resistance (at %.1f mm) to the press '
                                   'limit %.1f mm without the stop force: in the opening, not checked for the seat '
                                   '(%s)' % (mm(self.insert_bottom - first), mm(first), mm(self.insert_bottom), detail()))
                return
            problem = ('No contact: the plug tip went %.1f mm below the expected opening without reaching '
                       '%.0f N (%s). Check plug_tip_offset and the port height' % (mm(self.insert_bottom),
                       self.stop_force(), detail()))
        elif not math.isfinite(stop):
            problem = 'Force stop, but the TCP position is unknown (%s)' % detail()
        elif first is not None and stop - first >= entry:
            # Kept moving after the first resistance: went into the opening, then seated.
            self.finish_insert(learned, 'moved %.1f mm after the first resistance (at %.1f mm), stopped at '
                               '%.1f mm below the expected opening (%s)' % (mm(stop - first), mm(first), mm(stop), detail()))
            return
        else:
            # Not in: the plug is on the box surface (or the port rim). Search around it. The
            # surface is where the push-back started (a springy RJ45 latch keeps moving after).
            self.insert_surface = first if first is not None and math.isfinite(first) else stop
            self.get_logger().warn('Plug stopped at %.1f mm (%s): on the box surface, not in the port; '
                                   'searching around the target' % (mm(stop), detail()))
            self.lower_box_to_contact()
            above = self.insert_surface - max(0.0005, float(self.param('insertion_search_lift')))   # tip just above the surface
            previous = learned
            deepest = 0.0   # deepest below the surface in the search
            short = None    # in an opening, but the press ended (collision model) before the least depth
            for shift in self.search_points():
                if self.cancel.is_set():
                    raise RuntimeError('Stopped during the port search')
                total = (learned[0] + shift[0], learned[1] + shift[1])
                # Straight up 2 mm off the surface, across at that height, then press.
                # Not force-monitored (the tip is clear of the surface): normal straight-move speed.
                self.move_to(self.tcp_at_port(-above, shift=previous), cartesian=True)
                previous = total
                stop, first, peak = self.probe(total, self.insert_surface + depth + extra, above)
                if stop is not None and math.isfinite(stop):
                    deepest = max(deepest, stop - self.insert_surface)
                if stop is None:
                    # No force stop: the press ended at its (collision-model) limit, in an opening.
                    gone = self.insert_bottom - self.insert_surface
                    deepest = max(deepest, gone)
                    if gone >= least:
                        self.finish_insert(total, 'went %.1f mm below the surface without the stop force (%s): '
                                           'in the opening' % (mm(gone), detail()))
                        return
                    short = (total, gone)
                    break   # the opening is here; other places cannot be deeper
                if math.isfinite(stop) and stop - self.insert_surface >= max(depth - tolerance, least):
                    self.finish_insert(total, 'stopped %.1f mm below the box surface, expected %.1f +/- %.1f mm '
                                       '(%s)' % (mm(stop - self.insert_surface), mm(depth), mm(tolerance), detail()))
                    return
            problem = ('Plug did not drop into the port anywhere within %.1f mm of the target (%d tries; last: %s). '
                       'Check port_offset and the plug orientation (keying)'
                       % (mm(self.param('insertion_search_radius')), len(self.search_points()) + 1, detail()))
            if short is not None:
                problem = ('Plug is in an opening %+.1f, %+.1f mm from the target but could only go %.1f mm below '
                           'the box surface (collision model limit), less than the %.1f mm a %s plug needs: not '
                           'fully inserted (%s)' % (mm(short[0][0]), mm(short[0][1]), mm(short[1]), mm(least),
                                                    self.connector_type, detail()))
            elif least > 0.0 and deepest >= 0.003:
                problem = ('Plug went at most %.1f mm below the box surface, less than the %.1f mm a %s plug needs: '
                           'not inserted (%d tries; last: %s)' % (mm(deepest), mm(least), self.connector_type,
                                                                 len(self.search_points()) + 1, detail()))
        self.get_logger().error('Insertion check failed: ' + problem + '; lifting the plug out')
        try:
            self.move_to(self.tcp_at_port(self.param('align_height')), cartesian=True,
                         velocity_scale=self.param('insertion_velocity_scale')*3)
        except Exception as ex:
            problem += f'; lifting out failed too: {ex}'
        raise InsertionCheckFailed(problem)

    def learned_start(self):
        """Sideways start (m, relative to the insertion target) from this session's successful
        insertions: the average 'hole minus detected port', of the same approach side when there
        is one (a grip or tool error turns with the gripper, a camera error does not), replacing
        the static port offsets for this start. No history: (0, 0), the static offsets alone."""
        history = getattr(self, 'port_errors', [])
        raw = getattr(self, 'port_raw', None)
        if not self.param('insertion_learn_offset') or not history or raw is None:
            return (0.0, 0.0)
        side = getattr(self, 'insert_side', 'unknown')
        same = [e for e in history if e[0] == side] or history
        ex, ey = statistics.mean(e[1] for e in same), statistics.mean(e[2] for e in same)
        shift = (raw[0][0] + ex - self.port[0][0], raw[0][1] + ey - self.port[0][1])
        reach = float(self.param('insertion_search_radius'))
        size = math.hypot(*shift)
        if reach > 0.0 and size > reach:
            shift = (shift[0]*reach/size, shift[1]*reach/size)
        shift = (round(shift[0], 4), round(shift[1], 4))
        self.get_logger().info('Starting %+.1f, %+.1f mm from the target: %d earlier insertion(s) this session (%s) '
                               'found the hole %+.1f, %+.1f mm from the detected port' % (
                                   1000*shift[0], 1000*shift[1], len(same),
                                   side + ' side' if same is not history or all(e[0] == side for e in history) else 'any side',
                                   1000*ex, 1000*ey))
        return shift

    def lower_box_to_contact(self):
        """The plug met the box surface lower than the depth image put the box top (the top
        from the close-up varies by several mm): lower the box in the planning scene to the
        contact height, at most insertion_surface_correct_max, so the press is not cut short
        by a box that is modelled too high. Never raises it. The contact height also depends
        on plug_tip_offset (not measured), hence the small limit; the press stays force-guarded."""
        limit = float(self.param('insertion_surface_correct_max'))
        low = self.insert_surface
        if limit <= 0.0 or self.box is None or low is None or not math.isfinite(low) or low < 0.0005:
            return
        low = min(low, limit)
        box = copy.deepcopy(self.box)
        box.pose.position.z -= low
        try:
            self.update_scene(box)
            self.get_logger().info('Box surface felt %.1f mm below the modelled top: box lowered by %.1f mm in the '
                                   'planning scene for this insertion' % (1000*self.insert_surface, 1000*low))
        except Exception as ex:
            self.get_logger().warn(f'Box top not corrected from the contact: {ex}')

    def finish_insert(self, shift, text):
        tcp, _ = self.tcp_now()
        self.seated.pose.position.x, self.seated.pose.position.y = tcp[0], tcp[1]
        self.seated.pose.position.z = tcp[2]
        # Where the hole was relative to the DETECTED port (static offsets taken out), with the
        # approach side: the next insertions of this session start from the average of these.
        raw = getattr(self, 'port_raw', None)
        if raw is not None:
            error = (self.port[0][0] + shift[0] - raw[0][0], self.port[0][1] + shift[1] - raw[0][1])
            self.port_errors = getattr(self, 'port_errors', []) + [(getattr(self, 'insert_side', 'unknown'), *error)]
            text += '; hole %+.1f, %+.1f mm from the detected port' % (1000*error[0], 1000*error[1])
        if shift != (0.0, 0.0):
            offset = [float(v) for v in self.param('port_offset')]
            text += ('; found %+.1f, %+.1f mm from the target: set port_offset: [%.4f, %.4f] to start there'
                     % (1000*shift[0], 1000*shift[1], offset[0] + shift[0], offset[1] + shift[1]))
        self.get_logger().info('Inserted (force check): ' + text)
        self.depth_store(shift)

    # --- depth camera at the insertion (depth_reference.py) ------------------------------
    def depth_open(self):
        """Listen to the depth image for the insert stage only (it is a heavy topic)."""
        self.depth_image = None
        self.depth_pre = None
        self.depth_sub = None
        if not (self.param('insertion_depth_record') or self.param('insertion_depth_correct')):
            return
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        def keep(msg):
            self.depth_image = (time.monotonic(), msg)
        self.depth_sub = self.create_subscription(Image, self.param('insertion_depth_topic'), keep,
                                                  qos_profile_sensor_data, callback_group=self.group)

    def depth_close(self):
        if getattr(self, 'depth_sub', None) is not None:
            self.destroy_subscription(self.depth_sub)
        self.depth_sub = self.depth_image = None

    def depth_read(self, wait=3.0):
        """Signature of a depth image taken from now on (the arm is still), with the camera's
        viewing direction in the mission frame; None without an image."""
        if getattr(self, 'depth_sub', None) is None:
            return None
        start = time.monotonic()
        while time.monotonic() - start < wait and not self.cancel.is_set():
            image = self.depth_image
            if image is not None and image[0] > start + 0.15:   # taken after the arm stopped
                msg = image[1]
                try:
                    reading = depth_reference.signature(depth_reference.decode(
                        msg.encoding, msg.height, msg.width, msg.step, msg.data, bool(msg.is_bigendian)))
                    r = self.tf.lookup_transform(self.param('frame'), msg.header.frame_id,
                                                 rclpy.time.Time()).transform.rotation
                    axis = q_rotate(q_normalise((r.x, r.y, r.z, r.w)), (0.0, 0.0, 1.0))
                    reading['axis'] = [round(float(v), 3) for v in axis]
                    return reading
                except Exception as ex:
                    self.get_logger().warn(f'Depth reading not usable: {ex}')
                    return None
            time.sleep(0.03)
        self.get_logger().warn('No depth image on %s: insertion depth not read' % self.param('insertion_depth_topic'))
        return None

    def depth_start_shift(self, learned):
        """Before the first press, at align height above the target: read the depth, compare it
        with the history of successful insertions and, when allowed, start shifted along the
        camera's view by the difference. Returns the sideways shift (m, base x/y) to start at."""
        self.depth_pre = pre = self.depth_read()
        if pre is None:
            return learned
        history = depth_reference.History(self.param('insertion_depth_history'))
        side = getattr(self, 'insert_side', 'unknown')
        reference, spread, count = history.reference(self.connector_type, side)
        value, reason = depth_reference.correction(
            pre['centre'], reference, spread, count, int(self.param('insertion_depth_min_samples')),
            float(self.param('insertion_depth_max_spread')), float(self.param('insertion_depth_max_correction')))
        text = 'Depth before the press: %s (%.0f%% valid)' % (
            'none' if pre['centre'] is None else '%.1f mm' % (1000*pre['centre']), 100*pre['valid'])
        if reference is not None:
            text += '; %d successful %s insertion(s) from the %s side read %.1f +/- %.1f mm' % (
                count, self.connector_type, side, 1000*reference, 1000*spread)
        ax, ay, az = pre['axis']
        flat = math.hypot(ax, ay)
        if value is None:
            self.get_logger().info(f'{text}; no correction ({reason})')
            return learned
        if not self.param('insertion_depth_correct'):
            self.get_logger().info('%s; the difference is %+.1f mm along the camera view (insertion_depth_correct is '
                                   'off: not applied)' % (text, 1000*value))
            return learned
        if flat < 0.8:
            self.get_logger().info(f'{text}; no correction (the camera does not look sideways here: axis {pre["axis"]})')
            return learned
        ux, uy = ax/flat, ay/flat
        # Along the view: the depth difference. Across it: what the search learnt before.
        across = learned[0]*(-uy) + learned[1]*ux
        shift = (value*ux + across*(-uy), value*uy + across*ux)
        self.get_logger().info('%s; starting %+.1f, %+.1f mm from the target (%.1f mm along the camera view)' % (
            text, 1000*shift[0], 1000*shift[1], 1000*value))
        return shift

    def depth_store(self, shift):
        """After a successful insertion, with the plug in the port: store what the camera reads."""
        if getattr(self, 'depth_sub', None) is None or not self.param('insertion_depth_record'):
            return
        seated = self.depth_read()
        if seated is None:
            return
        record = dict(type=self.connector_type, side=getattr(self, 'insert_side', 'unknown'),
                      seated=seated, before=self.depth_pre,
                      found_shift=[round(float(v), 4) for v in shift])
        try:
            if self.port is not None:
                record['port'] = [round(float(v), 4) for v in self.port[0]]
            if self.box is not None:
                o = self.box.pose.orientation
                record['box_yaw_deg'] = round(math.degrees(2*math.atan2(o.z, o.w)), 1)
            depth_reference.History(self.param('insertion_depth_history')).append(record)
            self.get_logger().info('Depth with the plug in the port: %s (%.0f%% valid); stored in %s' % (
                'none' if seated['centre'] is None else '%.1f mm' % (1000*seated['centre']), 100*seated['valid'],
                self.param('insertion_depth_history')))
        except Exception as ex:
            self.get_logger().warn(f'Insertion depth not stored: {ex}')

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
        except Exception:
            self.table_contact.call_async(SetBool.Request(data=False))
            raise
        # Table contact stays allowed until the lift: the fingers rest on (and in the model,
        # slightly in) the table while gripping, and the lift must start from there.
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
            if self.sequence.all_done:
                return f'complete: all cables done ({self.inserted_count()} inserted)'
            if self.param('repeat'):
                self.sequence.restart()
                self.publish_status()
                return 'complete: starting next cable (repeat)'
            return 'complete: cable inserted and released; robot at home'
        if stage == 'home':
            if self.param('start_home'):
                self.go_home()
            wait = float(self.param('home_wait'))
            if wait > 0.0:
                self.get_logger().info('At home: waiting %.0f s before the scan' % wait)
                end = time.monotonic() + wait
                while time.monotonic() < end:
                    if self.cancel.is_set():
                        raise RuntimeError('Stopped while waiting at home')
                    time.sleep(0.1)
            try:
                self.scan_reference = self.tcp_now()
            except RuntimeError:
                self.scan_reference = None
        elif stage == 'scan_workspace':
            try:
                msg = self.scan_for_cable()
            except NothingLeft as ex:
                return self.end_of_cables(ex)
            self.rescans_done = 0   # new cable: box rescans count from zero
            self.rejected_boxes = []
            self.remember_scan_ports()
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
            if getattr(self, 'cable_headless', False):
                # Chosen cable, and the close-up still shows no connector head: not picked up.
                self.get_logger().warn('Close-up: no connector head on the chosen cable; going back home')
                self.go_home()
                raise ChoiceConflict('the close-up found no connector head on the chosen cable; the robot went '
                                     'back home', 'cable')
            if msg.connector_type != self.connector_type:
                # The close-up is the source of truth for the type (nearer, sharper view). A
                # pair chosen on the map is kept whatever the labels say.
                self.get_logger().warn(f'Close-up sees a {msg.connector_type} cable (the scan saw '
                                       f'{self.connector_type}): using {msg.connector_type}')
            o = self.grasp.pose.orientation
            self.grasp = self.grasp_in_base(msg, reference=(o.x, o.y, o.z, o.w))
            self.connector_type = msg.connector_type
            self.log_grasp('Close-up')
            self.get_logger().info(f'Close-up: {msg.connector_type} grasp refined')
            self.box_for_cable()   # the cable type is final here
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
            if self.param('fsr_grip_check'):
                self.fsr_open = self.fsr_reading()
            self.grip(self.param('closed_width'), require_object=True)
            if self.param('fsr_grip_check'):
                end = time.monotonic() + float(self.param('fsr_settle'))
                while time.monotonic() < end and not self.cancel.is_set():
                    time.sleep(0.02)
                try:
                    self.check_grip('after closing')
                except RuntimeError:
                    self.grip(self.param('open_width'))   # open again, so a retry closes afresh
                    raise
            self.holding = True   # pauses the vision rule for closed ports
            self.call(self.payload, SetBool.Request(data=True))
        elif stage == 'lift':
            lift = copy.deepcopy(self.grasp)
            lift.pose.position.z = getattr(self, 'above_height', self.param('waypoint_height'))
            self.move_to(lift, cartesian=True)
            if self.param('contact_descent'):
                self.call(self.table_contact, SetBool.Request(data=False))
            self.check_grip('after the lift')
        elif stage == 'move_fixture':
            # Waypoint 2: above the box from the scan, gripper still pointing down.
            self.move_to(self.above_box_pose())
            self.depth_after_ns = self.get_clock().now().nanoseconds
        elif stage == 'observe_ports':
            if self.param('port_source') == 'urdf':
                self.port = self.urdf_port()
            else:
                # Close-up of the box in use (another box may be in view too).
                near = (self.box.pose.position.x, self.box.pose.position.y) if self.box is not None else None
                self.box = self.observe_box(self.depth_after_ns, near=near)
                if self.box_index < len(self.box_candidates):
                    self.box_candidates[self.box_index] = self.box
                self.update_scene(self.box)
                self.port = self.detected_port(self.depth_after_ns)
            self.set_port_target(self.port[0], self.port[1])
        elif stage == 'refine_port':
            self.refine_port()
        elif stage == 'move_insert':
            # Turn the gripper once, high above the port; the rest is straight down. Tried in
            # order, each tested plan-only first so a blocked one never starts moving:
            #   per heading (far side, then robot side if allowed): staging 10 cm, 5 cm, 0 cm
            #   above the pre-insert pose with the whole descent checked as a straight line;
            #   then per heading: free-space move to the pre-insert pose, no straight-line check
            #   (pre_insert falls back to free-space moves if the straight descent is blocked).
            headings = self.port_headings()
            if not self.param('port_reverse_fallback'):
                headings = headings[:1]
            clearances = []
            for c in (self.param('staging_clearance'), 0.05, 0.0):
                if all(abs(c - d) > 1e-4 for d in clearances):
                    clearances.append(c)
            attempts = [(k, q, c, True) for k, q in enumerate(headings) for c in clearances]
            attempts += [(k, q, 0.0, False) for k, q in enumerate(headings)]
            reasons = []
            for k, q, clearance, line in attempts:
                staging, _ = self.staging_above_port(q, clearance)
                a, b = staging.pose.position, self.tcp_at_port(self.param('align_height'), q).pose.position
                follow_up = (b.x - a.x, b.y - a.y, b.z - a.z) if line else None
                try:
                    self.move_to(staging, follow_up=follow_up, execute=False)
                except RuntimeError as ex:
                    reasons.append(str(ex))
                    continue
                self.move_to(staging, follow_up=follow_up)
                self.port = (self.port[0], q)
                self.used_clearance = clearance
                self.straight_checked = line
                side = 'far' if (k == 0) != bool(self.param('port_flip_' + self.connector_type)) else 'robot'
                self.insert_side = side
                self.get_logger().info('Inserting %s from the %s side%s; %s' % (
                    self.connector_type, side, '' if k == 0 else ' (preferred side unreachable: PLUG TURNED 180 DEG)',
                    'staging %.0f mm above, straight descent checked' % (1000*clearance) if line
                    else 'free-space move to the pre-insert pose (no straight descent possible)'))
                break
            else:
                raise RuntimeError('Port cannot be reached in any heading or way: ' +
                                   (reasons[-1] if reasons else 'no heading'))
        elif stage == 'pre_insert':
            # Straight down from the staging pose: plug already pointing at the port. If the
            # straight line cannot be planned, collision-checked free-space moves instead
            # (only the force-checked press into the port must be straight).
            pre, align = self.tcp_at_port(self.param('pre_insert_height')), self.tcp_at_port(self.param('align_height'))
            for target in (pre, align):
                try:
                    self.move_to(target, cartesian=True, execute=False)
                    self.move_to(target, cartesian=True)
                except RuntimeError as ex:
                    self.get_logger().warn(f'Straight descent not possible ({ex}); free-space move instead')
                    self.move_to(target)
        elif stage == 'insert':
            self.call(self.contact, SetBool.Request(data=True))
            self.seated = self.tcp_at_port(-self.param('insertion_depth'))
            try:
                self.depth_open()
                if self.param('insertion_force_check'):
                    self.force_insert()
                else:
                    self.move_to(self.seated, cartesian=True,
                                 velocity_scale=self.param('insertion_velocity_scale'))
            except Exception:
                self.contact.call_async(SetBool.Request(data=False))
                raise
            finally:
                self.depth_close()
        elif stage == 'release':
            self.grip(self.param('open_width'))
            self.holding = False
            if self.port_detected:
                with self.targets_lock:
                    self.targets.mark_closed(self.port_detected[0], self.port_detected[1], 'inserted')
                self.retire_box()
                self.publish_targets()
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
            with self.targets_lock:
                self.targets.clear_selection()   # a choice lasts one cycle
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
                if isinstance(ex, (ChoiceConflict, NothingLeft)):
                    raise   # the operator chooses again / nothing to retry
                reason = str(ex)
                if isinstance(ex, WrongPorts) and not self.cancel.is_set():
                    return self.rescan_for_port(stage, reason, report)
                if (self.cancel.is_set() or self.sequence.failed or isinstance(ex, InsertionCheckFailed)
                        or (give_up and give_up(ex))):
                    raise
                if stage in self.RESCAN_STAGES and self.blocked_by_planning(reason):
                    # The same plan would fail the same way: no retries. Home, rescan, again.
                    return self.rescan_box(stage, reason, report)
                if attempt == retries:
                    raise RuntimeError(f'{stage} failed after {retries + 1} attempts: {reason}') from ex
                self.get_logger().warn(f'{stage} failed (attempt {attempt + 1} of {retries + 1}): {reason}; retrying')
                if report:
                    report(f'{stage} (retry {attempt + 1}/{retries}: {reason})')
                self.recover_robot(stage, reason)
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

    RESCAN_STAGES = ('move_fixture', 'move_insert', 'pre_insert')
    PLANNING_FAILURES = ('cannot be reached', 'Cartesian path incomplete', 'leaves the straight line',
                         'No arm configuration', 'collision', 'collide', 'Planning failed', 'IK')

    def blocked_by_planning(self, reason):
        """True when the move was refused at planning (collision / no reachable pose), not
        while executing: repeating it without new information cannot succeed."""
        return 'execution failed' not in reason and any(text in reason for text in self.PLANNING_FAILURES)

    def rescan_box(self, stage, reason, report=None):
        """Plug in hand, the way to the port is blocked: go home, look at the box again (it may
        have been moved to give clearance), update the scene and restart at move_fixture."""
        switched = self.switch_box(stage, reason, report)
        if switched:
            return switched
        done = getattr(self, 'rescans_done', 0)
        limit = max(0, int(self.param('box_rescans')))
        if done >= limit:
            raise RuntimeError(f'{stage} blocked after {done} rescans of the box from home (no retries: the '
                               f'same plan fails the same way): {reason}')
        self.rescans_done = done + 1
        text = f'{stage} blocked ({reason}); home and box rescan {done + 1}/{limit}'
        self.get_logger().warn(text)
        if report:
            report(text)
        self.recover_robot(stage, reason)
        if self.rearm.service_is_ready():
            self.call(self.rearm, Trigger.Request())
        before = [(b.pose.position.x, b.pose.position.y) for b in self.box_candidates] or (
            [(self.box.pose.position.x, self.box.pose.position.y)] if self.box is not None else [])
        self.call(self.named, MoveToNamed.Request(name='home', execute=True))
        end = time.monotonic() + float(self.param('home_wait'))
        while time.monotonic() < end:
            if self.cancel.is_set():
                raise RuntimeError('Stopped while waiting at home for the box rescan')
            time.sleep(0.1)
        self.scan_with_fallback(need_cable=False)
        new = self.box.pose.position
        # Against the nearest box seen before (several boxes may be in view).
        moved = min((math.dist((new.x, new.y), xy) for xy in before), default=float('nan'))
        self.get_logger().info('Rescan: port box at (%.3f, %.3f), %.0f mm from where it was; approaching again'
                               % (new.x, new.y, 1000*moved))
        self.port = None
        self.sequence.index = STEPS.index('move_fixture')
        self.publish_status()
        return f'{stage} blocked; box rescanned from home; next={self.sequence.next_step}'

    def switch_box(self, stage, reason, report=None):
        """Several port boxes in view and the one in use is blocked: use the next nearest one."""
        if self.box_index + 1 >= len(self.box_candidates):
            return None
        text = f'{stage} blocked at port box {self.box_index + 1} ({reason}); trying port box {self.box_index + 2}'
        self.get_logger().warn(text)
        if report:
            report(text)
        self.recover_robot(stage, reason)
        if self.rearm.service_is_ready():
            self.call(self.rearm, Trigger.Request())
        self.choose_box(self.box_candidates, self.box_index + 1)
        self.port = None
        self.sequence.index = STEPS.index('move_fixture')
        self.publish_status()
        return f'{stage} blocked; switched to port box {self.box_index + 1}; next={self.sequence.next_step}'

    def recover_robot(self, stage, reason):
        """Real UR5e between retries: if the robot program stopped, resend it, unless the robot
        is in a protective/emergency stop (then fail: the operator must check and unlock)."""
        if self.program_running is not False:
            return   # running, or not a real robot (no program topic)
        mode = ''
        if self.safety_mode is not None and self.safety_mode.service_is_ready():
            try:
                from ur_dashboard_msgs.srv import GetSafetyMode
                reply = self.wait(self.safety_mode.call_async(GetSafetyMode.Request()), 10.0)
                mode = reply.answer or str(reply.safety_mode.mode)
                if reply.safety_mode.mode not in (1, 2):   # not NORMAL / REDUCED
                    raise RuntimeError(f'Robot stopped during {stage}: {mode}. Check the robot, then '
                                       f'scripts/cablebot.sh robot-unlock and run again (last error: {reason})')
            except RuntimeError:
                raise
            except Exception:
                pass
        self.get_logger().warn(f'Robot program not running during {stage} ({mode or "safety mode unknown"}); '
                               'resending it')
        if not self.resend_program.service_is_ready():
            raise RuntimeError(f'Robot program stopped during {stage} and cannot be resent: {reason}')
        self.call(self.resend_program, Trigger.Request())
        end = time.monotonic() + 15.0
        while time.monotonic() < end and not self.cancel.is_set():
            if self.program_running:
                time.sleep(1.0)
                return
            time.sleep(0.2)
        raise RuntimeError(f'Robot program stopped during {stage} and did not restart: {reason}')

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
        stage = self.sequence.next_step
        try:
            response.message = self.perform_with_retries()
            response.success = True
        except ChoiceConflict as ex:
            response.message = self.conflict_stop(stage, ex)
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
        """Manual full reset: the workspace is assumed reset by hand, so every port opens again."""
        return self.clear_state(response, full=True)

    def resume(self, request, response):
        """Continue after a failure or stop: closed ports and the cable count stay, the next cable
        starts from home. Remove any plug left in the gripper or half-inserted first."""
        if not (self.sequence.failed or self.cancel.is_set()):
            response.message = 'Nothing to continue from: the mission has not failed or stopped'
            return response
        return self.clear_state(response, full=False)

    def next_cable(self, request, response):
        """Automatic reset between cables: back to the scan, everything learnt so far kept."""
        if not self.lock.acquire(blocking=False):
            response.message = 'Mission busy'
            return response
        try:
            if self.sequence.failed or self.cancel.is_set():
                response.message = 'The mission failed or was stopped: Continue or Reset all first'
            elif self.sequence.next_step != 'complete':
                response.message = f'The current cable is not finished (next: {self.sequence.next_step})'
            else:
                self.sequence.restart()
                self.forget_cable()
                response.success = True
                response.message = f'Next cable ({self.sequence.cycle + 1}); next={self.sequence.next_step}'
        finally:
            self.lock.release()
            self.publish_status()
        return response

    def forget_cable(self):
        """Per-cable state; the scene box and closed ports stay."""
        self.cable_scan = self.port = self.grasp = self.seated = self.connector_type = None
        self.port_detected = None
        self.port_raw = None
        self.rescans_done = 0
        self.rejected_boxes = []

    def clear_state(self, response, full):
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
            if self.table_contact.service_is_ready():
                self.call(self.table_contact, SetBool.Request(data=False))
            if full:
                self.known_ports = []
                self.port_errors = []
                self.sequence = Sequence()
                self.box = None
                self.box_candidates, self.box_index = [], 0
            else:
                # The plug was taken out by hand: drop it from the planning scene too.
                for client in (self.payload, self.contact):
                    if client.service_is_ready():
                        self.call(client, SetBool.Request(data=False))
                self.sequence.resume()
            self.forget_cable()
            with self.targets_lock:
                if full:
                    self.targets.reset()   # closed ports open again, choice dropped
                else:
                    self.targets.clear_selection()   # a choice lasts one cycle
                self.conflict = None
            self.holding = False
            self.publish_targets()
            response.success = True
            response.message = ('Full reset: sequence, closed ports and choice cleared; motion latch rearmed; '
                                'robot/grip/payload state unchanged' if full else
                                f'Continuing with cable {self.sequence.cycle + 1} from home; '
                                f'{self.inserted_count()} closed port(s) kept; motion latch rearmed')
        except Exception as ex:
            self.cancel.set()
            response.message = str(ex)
        finally:
            self.lock.release()
            self.publish_status()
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
                    if not self.param('repeat') or self.sequence.all_done:
                        break
                    self.sequence.restart()
                    continue
                handle.publish_feedback(ExecuteTask.Feedback(stage=stage))
                # Repeat mode ends cleanly when no further cable (or free port) is found: the
                # scan stage then finishes the sequence (scan_for_cable, end_of_cables).
                self.perform_with_retries(
                    report=lambda text: handle.publish_feedback(ExecuteTask.Feedback(stage=text)))
            result.success = True
            result.reason = (f'All cables done: {self.inserted_count()} inserted, robot at home' if self.sequence.all_done
                             else 'Cable cycle complete: inserted, released, robot at home')
            handle.succeed()
        except ChoiceConflict as ex:
            result.reason = self.conflict_stop(self.sequence.next_step, ex)
            handle.abort()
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
