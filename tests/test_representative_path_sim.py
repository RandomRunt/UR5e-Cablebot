"""Headless FAKE-hardware integration for the Gateway 2 motion deliverable.

Starts the sim (UR5e + gripper + table/boundaries + PC/backplate) in isolated DDS
domain 98 with FAKE execution enabled, then checks:
  * every collision object is present and the start state is collision-free,
  * TF has the gripper TCP, port and cable frames,
  * /motion/named home plans,
  * the representative path Home -> Approach -> Pick -> Move-to-PC -> Align
    (plus retreat/return) EXECUTES end to end on fake hardware,
  * a target inside the PC is rejected,
  * the full MISSION cycle (home, D435 scan, pick, above the box, port check, turn,
    insert 10 mm, release, retreat, home) runs on the real motion endpoint and real
    perception, with RENDERED D435 images and a mock gripper.
No physical devices. Usage: python3 tests/test_representative_path_sim.py [--launcher ros2]
(--launcher ros2 bypasses scripts/cablebot.sh's Ubuntu 22.04 check.)
"""
import argparse, os, signal, subprocess, time
import rclpy
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
from tf2_ros import Buffer, TransformListener
from cablebot_interfaces.srv import MoveToNamed, MoveToPose

SIM_ARGS = ['robot_mode:=fake', 'launch_robot:=true', 'launch_d435:=false',
            'launch_perception:=false', 'launch_gripper:=false', 'launch_mission:=false',
            'simulation_scene:=true', 'end_effector:=gripper', 'workcell:=true', 'tcp_link:=auto']
OBJECTS = {'table', 'backWall', 'sideWall', 'frontWall', 'ceiling', 'pc_case', 'backplate'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--launcher', choices=['cli', 'ros2'], default='cli')
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID='98', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR='/tmp/cablebot-path-smoke-logs')
    extra = ['launch_rviz:=false', 'execute:=true', 'scene_ready:=true', 'velocity_scale:=0.5']
    command = (['scripts/cablebot.sh', 'sim'] if args.launcher == 'cli'
               else ['ros2', 'launch', 'cablebot_bringup', 'pickup.launch.py'] + SIM_ARGS)
    log = open('/tmp/cablebot-path-smoke.log', 'w')
    proc = subprocess.Popen(command + extra, stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('representative_path_smoke')
    joints = []
    node.create_subscription(JointState, '/joint_states', joints.append, 10)
    tf = Buffer()
    TransformListener(tf, node)

    def call(client, request, timeout=60):
        assert client.wait_for_service(timeout_sec=60), client.srv_name
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        assert future.done(), client.srv_name + ' timeout'
        return future.result()
    try:
        get = node.create_client(GetPlanningScene, '/get_planning_scene')
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        deadline = time.monotonic() + 60
        ids = set()
        while time.monotonic() < deadline and not (OBJECTS <= ids and joints):
            ids = {o.id for o in call(get, request).scene.world.collision_objects}
            rclpy.spin_once(node, timeout_sec=0.3)
        assert OBJECTS <= ids, ids
        print('World objects:', sorted(ids), flush=True)
        check = node.create_client(GetStateValidity, '/check_state_validity')
        req = GetStateValidity.Request(group_name='ur_manipulator')
        req.robot_state.joint_state = joints[-1]
        validity = call(check, req)
        print('Start state valid with gripper:', validity.valid, flush=True)
        assert validity.valid, [(c.contact_body_1, c.contact_body_2) for c in validity.contacts]
        for frame in ('gripper_tcp', 'port_usb_a', 'port_rj45', 'cable_pick', 'pc_backplate'):
            deadline = time.monotonic() + 10
            while not tf.can_transform('base_link', frame, rclpy.time.Time()):
                assert time.monotonic() < deadline, 'missing TF ' + frame
                rclpy.spin_once(node, timeout_sec=0.1)
        print('TF frames present', flush=True)
        home = call(node.create_client(MoveToNamed, '/motion/named'), MoveToNamed.Request(name='home'))
        print('Home plan:', home.success, home.reason, flush=True)
        assert home.success, home.reason
        inside = MoveToPose.Request()
        inside.target.header.frame_id = 'base_link'
        inside.target.pose.position.x, inside.target.pose.position.y, inside.target.pose.position.z = 0.475, 0.30, 0.05
        inside.target.pose.orientation.x = 1.0
        rejected = call(node.create_client(MoveToPose, '/motion/move'), inside)
        print('Target inside PC:', rejected.success, rejected.reason, flush=True)
        assert not rejected.success
        # Twice: the second run proves the scene is clean afterwards (held box removed).
        for run in (1, 2):
            demo = subprocess.run(['ros2', 'run', 'cablebot_mission', 'representative_path', '--ros-args',
                                   '-p', 'execute:=true'], capture_output=True, text=True, timeout=600)
            summary = demo.stdout[demo.stdout.find('Representative path summary'):]
            print('Run %d: %s' % (run, summary), flush=True)
            assert demo.returncode == 0, demo.stdout + demo.stderr
            assert summary.count(' OK ') == 9, summary
        scene = call(get, request).scene
        assert 'held_connector' not in {o.id for o in scene.world.collision_objects}
        # Full mission cycle on the REAL MoveIt endpoint and REAL perception code (fake
        # hardware): rendered D435 images, mock gripper, cable and box in any orientation.
        config = 'src/cablebot_bringup/config/bringup.yaml'
        helpers = []
        for command in (['ros2', 'run', 'cablebot_bringup', 'sim_d435', '--ros-args',
                         '-p', 'scene:=0.30,0.20,45.0,0.50,0.30,60.0'],
                        ['ros2', 'run', 'cablebot_perception', 'cable_pose_estimator', '--ros-args',
                         '--params-file', config],
                        ['ros2', 'run', 'cablebot_gripper', 'gripper_controller', '--ros-args', '-p', 'mode:=mock'],
                        ['ros2', 'run', 'cablebot_mission', 'mission_controller', '--ros-args', '--params-file', config,
                         '-p', 'pickup_orientation_calibrated:=true', '-p', 'operation_timeout:=90.0']):
            helpers.append(subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True))
        time.sleep(5)
        try:
            from std_srvs.srv import Trigger
            step = node.create_client(Trigger, '/mission/next')
            stages = []
            while True:
                reply = call(step, Trigger.Request(), timeout=150)
                print('Mission:', reply.success, reply.message, flush=True)
                assert reply.success, reply.message
                if reply.message.startswith('complete'):
                    break
                stages.append(reply.message.split()[0])
            from cablebot_mission.sequence import STEPS
            assert stages == list(STEPS), stages
        finally:
            for helper in helpers:
                os.killpg(helper.pid, signal.SIGINT)
                try:
                    helper.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(helper.pid, signal.SIGKILL)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        log.close()


if __name__ == '__main__':
    main()
