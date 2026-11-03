"""Gateway 2 representative MoveIt path: Home -> Approach -> Pick -> Move-to-PC -> Align.

Targets come from TF frames published by robot_state_publisher from
cablebot_description/config/workcell.yaml (cable_pick, port_*), or optionally
from a live /cable_pose detection. Every stage goes through the existing
/motion/* endpoints, so the same execution, scene and stop gates apply:

  home        /motion/named  home                 free-space (OMPL RRTConnect)
  approach    /motion/move   above the cable      free-space (RRTConnect)
  pick        /motion/move   down to grasp        Cartesian (straight line)
  grasp       gripper CLOSE (optional) + attach held-connector collision box
  lift        /motion/move   back up              Cartesian
  move_to_pc  /motion/move   pre-align standoff   free-space (RRTConnect)
  align       /motion/move   along the port axis  Cartesian
  retreat     /motion/move   back to pre-align    Cartesian
  return_home /motion/named  home                 free-space

Plan-only unless execute:=true AND the motion endpoint was launched with
execute:=true scene_ready:=true. confirm:=true waits for Enter before each stage.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
from cablebot_interfaces.msg import ConnectorDetection
from cablebot_interfaces.srv import GripperControl, MoveToNamed, MoveToPose
from .geometry import (make_pose, offset_pose, plug_tip_yaw, q_from_rpy, q_multiply, q_normalise,  # noqa: F401
                       q_rotate, tool_pose_at_frame)

STAGES = ['home', 'approach', 'pick', 'grasp', 'lift', 'move_to_pc', 'align', 'retreat', 'return_home']


class RepresentativePath(Node):
    def __init__(self):
        super().__init__('representative_path')
        p = self.declare_parameter
        p('frame', 'base_link')
        p('execute', False)
        p('confirm', False)
        p('stages', STAGES)
        p('pick_frame', 'cable_pick')
        p('port_frame', 'port_usb_a')
        p('use_detection', False)       # take grasp POSITION from /cable_pose instead of pick_frame
        p('detection_timeout', 10.0)
        p('use_gripper', False)         # /gripper/control OPEN before approach, CLOSE at grasp
        p('attach_payload', True)       # /motion/held_connector during transfer
        p('detach_at_end', True)
        # Tool orientation relative to the target frame (see docs/MOTION_PLANNING.md).
        p('pick_grasp_rpy', [math.pi, 0.0, 0.0])     # tool z down onto the cable, x along plug
        p('port_grasp_rpy', [0.0, math.pi/2, 0.0])   # same grasp; plug tip along port +z
        p('approach_height', 0.10)      # m above grasp for approach / lift
        p('pre_align_distance', 0.10)   # m plug tip to port face before the Cartesian align
        p('align_distance', 0.04)       # m plug tip to port face after align (no contact)
        p('plug_tip_offset', 0.028)     # m from TCP (grasp centre) to plug tip along the plug
        p('grasp_min_tcp_height', 0.005)  # m; held box clears the table; finger tips 3 mm off
        p('service_timeout', 400.0)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)  # spun by our own spin calls
        self.move = self.create_client(MoveToPose, '/motion/move')
        self.named = self.create_client(MoveToNamed, '/motion/named')
        self.payload = self.create_client(SetBool, '/motion/held_connector')
        self.gripper = self.create_client(GripperControl, '/gripper/control')
        self.markers = self.create_publisher(MarkerArray, '/representative_path/targets', 10)
        self.status = self.create_publisher(String, '/representative_path/status', 10)
        self.detection = None
        self.create_subscription(ConnectorDetection, '/cable_pose', self.on_detection, 10)
        self.results = []

    def param(self, name):
        return self.get_parameter(name).value

    def on_detection(self, msg):
        self.detection = msg

    def call(self, client, request):
        timeout = float(self.param('service_timeout'))
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(client.srv_name + ' unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(client.srv_name + ' timed out')
        return future.result()

    def lookup(self, frame):
        base = self.param('frame')
        deadline = time.monotonic() + 10.0
        while True:
            try:
                t = self.tf.lookup_transform(base, frame, rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x, tr.y, tr.z), q_normalise((r.x, r.y, r.z, r.w))
            except Exception as ex:  # TF not yet received
                if time.monotonic() > deadline:
                    raise RuntimeError(f'No TF {base} -> {frame}: {ex}')
                rclpy.spin_once(self, timeout_sec=0.1)

    def detected_grasp(self):
        deadline = time.monotonic() + float(self.param('detection_timeout'))
        while self.detection is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.detection is None:
            raise RuntimeError('No /cable_pose detection received')
        msg = self.detection
        base = self.param('frame')
        g = msg.grasp_pose.position
        o = msg.grasp_pose.orientation
        tf_q = (0.0, 0.0, 0.0, 1.0)
        xyz = (g.x, g.y, g.z)
        if msg.header.frame_id != base:
            t = self.tf.lookup_transform(base, msg.header.frame_id, rclpy.time.Time())
            tr, r = t.transform.translation, t.transform.rotation
            tf_q = (r.x, r.y, r.z, r.w)
            v = q_rotate((r.x, r.y, r.z, r.w), xyz)
            xyz = (v[0] + tr.x, v[1] + tr.y, v[2] + tr.z)
        # Detection +x = plug tip direction (only when the detector resolved it).
        yaw = plug_tip_yaw(q_multiply(tf_q, (o.x, o.y, o.z, o.w))) if msg.orientation_resolved else None
        return xyz, yaw

    def targets(self):
        pick_xyz, pick_q = self.lookup(self.param('pick_frame'))
        if self.param('use_detection'):
            pick_xyz, yaw = self.detected_grasp()
            self.get_logger().info('Using detected grasp position %.3f %.3f %.3f' % pick_xyz)
            if yaw is not None:
                # cable_pick convention: frame +x points AWAY from the plug tip.
                pick_q = q_from_rpy(0.0, 0.0, yaw + math.pi)
                self.get_logger().info('Plug tip direction %.1f deg; grasping across it' % math.degrees(yaw))
        # Finger tips reach below the TCP: never send them into the table.
        pick_xyz = (pick_xyz[0], pick_xyz[1], max(pick_xyz[2], float(self.param('grasp_min_tcp_height'))))
        port_xyz, port_q = self.lookup(self.param('port_frame'))
        tip = float(self.param('plug_tip_offset'))
        grasp = tool_pose_at_frame(pick_xyz, pick_q, self.param('pick_grasp_rpy'), (0, 0, 0))
        above = offset_pose(grasp, (0.0, 0.0, -float(self.param('approach_height'))))
        rpy = self.param('port_grasp_rpy')
        # TCP sits plug_tip_offset behind the plug tip, which faces +z of the port frame.
        pre = tool_pose_at_frame(port_xyz, port_q, rpy,
                                 (0, 0, -(float(self.param('pre_align_distance')) + tip)))
        align = tool_pose_at_frame(port_xyz, port_q, rpy,
                                   (0, 0, -(float(self.param('align_distance')) + tip)))
        return {'approach': above, 'pick': grasp, 'lift': above,
                'move_to_pc': pre, 'align': align, 'retreat': pre}

    def publish_markers(self, targets):
        out = MarkerArray()
        colours = {'approach': (0.2, 0.6, 1.0), 'pick': (0.1, 0.9, 0.1), 'move_to_pc': (1.0, 0.6, 0.0),
                   'align': (1.0, 0.1, 0.1)}
        for i, (name, pose) in enumerate((k, v) for k, v in targets.items() if k in colours):
            for axis, (scale_q, colour) in enumerate([((0, 0, 0, 1), (1.0, 0.0, 0.0)),
                                                       (q_from_rpy(0, 0, math.pi/2), (0.0, 1.0, 0.0)),
                                                       (q_from_rpy(0, -math.pi/2, 0), (0.0, 0.0, 1.0))]):
                m = Marker(ns='targets_axes', id=i*3 + axis, type=Marker.ARROW, action=Marker.ADD)
                m.header.frame_id = self.param('frame')
                q = q_multiply((pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                pose.orientation.w), scale_q)
                m.pose = make_pose((pose.position.x, pose.position.y, pose.position.z), q)
                m.scale.x, m.scale.y, m.scale.z = 0.05, 0.004, 0.004
                m.color.r, m.color.g, m.color.b, m.color.a = (*colour, 0.9)
                out.markers.append(m)
            t = Marker(ns='targets_text', id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            t.header.frame_id = self.param('frame')
            t.pose = make_pose((pose.position.x, pose.position.y, pose.position.z + 0.03), (0, 0, 0, 1))
            t.scale.z = 0.02
            t.color.r, t.color.g, t.color.b, t.color.a = (*colours[name], 1.0)
            t.text = name
            out.markers.append(t)
        self.markers.publish(out)

    def report(self, stage, ok, reason, started):
        line = '%-11s %-4s %5.1fs  %s' % (stage, 'OK' if ok else 'FAIL', time.monotonic() - started, reason)
        self.results.append(line)
        self.status.publish(String(data=line))
        if ok:
            self.get_logger().info(line)
        else:
            self.get_logger().error(line)

    def pose_move(self, pose, cartesian, execute, follow_up=None):
        req = MoveToPose.Request(cartesian=cartesian, execute=execute)
        if follow_up is not None:
            req.follow_up.x, req.follow_up.y, req.follow_up.z = follow_up
        req.target = PoseStamped(pose=pose)
        req.target.header.frame_id = self.param('frame')
        res = self.call(self.move, req)
        reason = res.reason + ('  fraction=%.3f' % res.fraction if cartesian else '')
        return res.success, reason

    def run(self):
        execute = bool(self.param('execute'))
        selected = list(self.param('stages'))
        unknown = set(selected) - set(STAGES)
        if unknown:
            raise RuntimeError('Unknown stages: ' + ', '.join(sorted(unknown)))
        targets = self.targets()
        self.publish_markers(targets)
        self.get_logger().info('Representative path (%s): %s' % ('EXECUTE' if execute else 'plan-only',
                                                                  ' -> '.join(selected)))
        if not execute:
            self.get_logger().warning('Plan-only: each stage is planned from the CURRENT robot state, so '
                                      'later stages show what would be planned if earlier ones had not '
                                      'moved the arm. Use execute:=true in fake mode for the full sequence.')
        if self.param('use_gripper') and 'approach' in selected and execute:
            self.call(self.gripper, GripperControl.Request(command='OPEN'))
        for stage in selected:
            if self.param('confirm'):
                input(f'[{stage}] press Enter to {"EXECUTE" if execute else "plan"} (Ctrl+C aborts) ')
            started = time.monotonic()
            self.status.publish(String(data='running ' + stage))
            if stage in ('home', 'return_home'):
                res = self.call(self.named, MoveToNamed.Request(name='home', execute=execute))
                ok, reason = res.success, res.reason
            elif stage == 'grasp':
                ok, reason = True, 'no gripper command (use_gripper false)'
                if self.param('use_gripper') and execute:
                    connector = self.param('port_frame').replace('port_', '', 1)
                    res = self.call(self.gripper, GripperControl.Request(command='CLOSE', connector_type=connector))
                    ok, reason = res.success, 'gripper CLOSE: ' + res.reason
                if ok and self.param('attach_payload'):
                    res = self.call(self.payload, SetBool.Request(data=True))
                    reason += '; held connector: ' + res.message
                    if not res.success:
                        self.get_logger().warning('Held-connector box not attached: ' + res.message)
            else:
                cartesian = stage in ('pick', 'lift', 'align', 'retreat')
                follow = None
                if stage in ('approach', 'move_to_pc'):
                    # The straight line that comes next must stay feasible.
                    nxt = targets['pick' if stage == 'approach' else 'align'].position
                    cur = targets[stage].position
                    follow = (nxt.x - cur.x, nxt.y - cur.y, nxt.z - cur.z)
                ok, reason = self.pose_move(targets[stage], cartesian, execute, follow)
            self.report(stage, ok, reason, started)
            if not ok and execute:
                break  # Never continue a physical sequence after a failed stage.
        if self.param('attach_payload') and self.param('detach_at_end'):
            self.call(self.payload, SetBool.Request(data=False))
        print('\n'.join(['', 'Representative path summary%s:' % ('' if execute else
                         ' (plan-only, every stage planned from the CURRENT state)')] + self.results), flush=True)
        return all(' OK ' in r for r in self.results) and len(self.results) == len(selected)


def main(args=None):
    rclpy.init(args=args)
    node = RepresentativePath()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        node.get_logger().warning('Aborted; calling /motion/stop')
        stop = node.create_client(Trigger, '/motion/stop')
        if stop.wait_for_service(timeout_sec=2.0):
            future = stop.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    except Exception as ex:
        node.get_logger().error(str(ex))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
