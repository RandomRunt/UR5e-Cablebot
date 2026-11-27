"""Gripper/workcell description, scene, launch and representative-path geometry.

Offline: builds xacro models and launch actions, starts no ROS nodes.
"""
import importlib.util
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_bringup'))
sys.path.insert(0, str(ROOT / 'src/cablebot_mission'))
from cablebot_bringup.simulation_scene import scene_from_configs, workcell_objects  # noqa: E402
from cablebot_mission import representative_path as rp  # noqa: E402

MODEL = {'name': 'ur', 'ur_type': 'ur5e', 'use_fake_hardware': 'true', 'safety_limits': 'true'}


def load_launch():
    spec = importlib.util.spec_from_file_location('robot', ROOT / 'src/cablebot_bringup/launch/robot_sim.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def axis(q, v):
    return rp.q_rotate(q, v)


class MotionDescriptionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.share = Path(get_package_share_directory('cablebot_description'))
        cls.workcell = yaml.safe_load((cls.share / 'config/workcell.yaml').read_text())
        cls.gripper = yaml.safe_load((cls.share / 'config/gripper.yaml').read_text())
        cls.robot = load_launch()

    def model(self, **mappings):
        return ET.fromstring(xacro.process_file(str(self.share / 'urdf/cablebot.urdf.xacro'),
                                                mappings={**MODEL, **mappings}).toxml())

    def context(self, **overrides):
        c = LaunchContext()
        c.launch_configurations.update(
            robot_mode='fake', robot_ip='', robot_calibration='', pickup_config='', tcp_link='auto',
            execute='false', scene_ready='false', launch_rviz='false', simulation_scene='auto',
            end_effector_stub='false', end_effector='gripper', workcell='true',
            gripper_config='', workcell_config='', velocity_scale='')
        c.launch_configurations.update(overrides)
        return c

    def test_gripper_links_collision_and_tcp(self):
        model = self.model()
        links = {l.attrib['name']: l for l in model.findall('link')}
        for name in ('gripper_base_link', 'gripper_jaws_link', 'gripper_tcp'):
            self.assertIn(name, links)
        self.assertIsNotNone(links['gripper_base_link'].find('collision/geometry/box'))
        self.assertIsNotNone(links['gripper_jaws_link'].find('collision/geometry/box'))
        mesh = links['gripper_base_link'].find('visual/geometry/mesh').attrib['filename']
        self.assertTrue((self.share / mesh.split('package://cablebot_description/')[1]).is_file())
        # Team CAD: four fixed body parts as meshes; the fingers are moving markers, not model visuals.
        body = [v.find('geometry/mesh').attrib['filename'] for v in links['gripper_body_link'].findall('visual')]
        self.assertEqual(len(body), 4)
        for name in body + ['package://cablebot_description/meshes/gripper/%s.stl' % f
                            for f in ('left_finger', 'right_finger')]:
            self.assertTrue((self.share / name.split('package://cablebot_description/')[1]).is_file(), name)
        self.assertIsNone(links['gripper_jaws_link'].find('visual'))
        self.assertIsNotNone(links['gripper_body_link'].find('collision/geometry/box'))
        joints = {j.attrib['name']: j for j in model.findall('joint')}
        self.assertEqual(joints['gripper_mount_joint'].find('parent').attrib['link'], 'tool0')
        tcp = [float(v) for v in joints['gripper_tcp_joint'].find('origin').attrib['xyz'].split()]
        self.assertEqual(tcp, self.gripper['tcp']['xyz'])
        # TCP must lie inside the jaw envelope (z range) so grasp targets are reachable.
        jaw = self.gripper['jaws_collision']
        self.assertLessEqual(tcp[2], jaw['xyz'][2] + jaw['size'][2] / 2)

    def test_workcell_frames_visuals_and_no_robot_collision(self):
        model = self.model()
        links = {l.attrib['name']: l for l in model.findall('link')}
        for name in ['pc_case_link', 'pc_backplate', 'cable_pick'] + [p['name'] for p in self.workcell['ports']]:
            self.assertIn(name, links)
            # Workcell geometry is a MoveIt WORLD object, never robot self-collision.
            self.assertIsNone(links[name].find('collision'))
        # Cameras are published only when calibrated, on their configured parent.
        joints = {j.attrib['name']: j for j in model.findall('joint')}
        for camera in self.workcell.get('cameras', []):
            if camera['calibrated']:
                self.assertIn(camera['name'], links)
                joint = joints[camera['name'] + '_mount_joint']
                self.assertEqual(joint.find('parent').attrib['link'], camera['parent'])
            else:
                self.assertNotIn(camera['name'], links)
        self.assertEqual(len(links), len(set(links)))

    def test_options(self):
        bare = {l.attrib['name'] for l in self.model(end_effector='none', workcell='false',
                                                     table_visual='false').findall('link')}
        self.assertFalse({'gripper_tcp', 'pc_backplate', 'table_link'} & bare)
        stub = {l.attrib['name'] for l in self.model(end_effector='stub').findall('link')}
        self.assertIn('end_effector_stub_link', stub)
        self.assertNotIn('gripper_base_link', stub)

    def test_workcell_scene_objects(self):
        objects = {o['id']: o for o in workcell_objects(self.workcell)}
        self.assertEqual(set(objects), {'pc_case', 'backplate'})
        bp = self.workcell['backplate']
        # Backplate box centre sits half its thickness INTO the PC (along local +z).
        inward = rp.q_rotate(rp.q_from_rpy(*bp['rpy']), (0, 0, bp['size'][2] / 2))
        for i in range(3):
            self.assertAlmostEqual(objects['backplate']['xyz'][i], bp['xyz'][i] + inward[i], places=6)
        # Ports face UP: insertion direction (+z of the backplate) points down.
        self.assertAlmostEqual(rp.q_rotate(rp.q_from_rpy(*bp['rpy']), (0, 0, 1))[2], -1.0, places=6)
        scene = scene_from_configs([yaml.safe_load((self.share / 'config/simulation_scene.yaml').read_text()),
                                    self.workcell])
        ids = [o.id for o in scene.world.collision_objects]
        self.assertEqual(ids, ['table', 'backWall', 'sideWall', 'frontWall', 'ceiling', 'pc_case', 'backplate'])
        with self.assertRaises(ValueError):
            workcell_objects({**self.workcell, 'frame_id': 'base_link'})

    def test_flat_plug_grasp_and_vertical_insertion(self):
        from cablebot_mission.geometry import (pick_tool_q, plug_tip_yaw, port_tcp_pose, pose_q,
                                               q_from_rpy, q_rotate)
        close = lambda a, b: [self.assertAlmostEqual(x, y, places=6) for x, y in zip(a, b)]
        for yaw in (0.0, 0.7, -2.0, math.pi):
            q = pick_tool_q(yaw)
            close(q_rotate(q, (0, 0, 1)), (0, 0, -1))                       # tool points down
            close([-v for v in q_rotate(q, (1, 0, 0))], (math.cos(yaw), math.sin(yaw), 0))  # tip along -x
            self.assertAlmostEqual(math.cos(plug_tip_yaw(q_from_rpy(0, 0, yaw)) - yaw), 1.0, places=6)
        with self.assertRaises(ValueError):
            plug_tip_yaw(q_from_rpy(0, math.pi / 2, 0))                     # plug standing up
        # Upward-facing port (backplate frame flipped about x): plug tip straight down
        # into the port, gripper body horizontal pointing back toward the robot (-x).
        port_xyz, port_q = (0.475, 0.25, 0.08), q_from_rpy(math.pi, 0, 0)
        seated = port_tcp_pose(port_xyz, port_q, [0.0, math.pi / 2, 0.0], 0.028, -0.010)
        tq = pose_q(seated)
        tip_dir = [-v for v in q_rotate(tq, (1, 0, 0))]
        close(tip_dir, (0, 0, -1))
        close([-v for v in q_rotate(tq, (0, 0, 1))], (-1, 0, 0))
        p = seated.position
        close((p.x + 0.028 * tip_dir[0], p.y, p.z + 0.028 * tip_dir[2]), (0.475, 0.25, 0.08 - 0.010))

    def test_camera_body_collision_and_tool_acm(self):
        cam = next(c for c in self.workcell['cameras'] if c['name'] == 'camera_link')
        links = {l.attrib['name']: l for l in self.model().findall('link')}
        if not cam['calibrated'] or 'collision' not in cam:
            self.skipTest('camera body collision not configured')
        self.assertIsNotNone(links['camera_link'].find('collision'))
        c = self.context()
        semantic = ET.fromstring(evaluate_parameters(c, self.robot.start(c)[1]._Node__parameters)[1]
                                 ['robot_description_semantic'])
        pairs = {frozenset((d.attrib['link1'], d.attrib['link2'])) for d in semantic.findall('disable_collisions')}
        self.assertIn(frozenset(('gripper_base_link', 'camera_link')), pairs)
        self.assertIn(frozenset(('wrist_3_link', 'camera_link')), pairs)

    def test_launch_models_match_and_scene_required(self):
        c = self.context()
        actions = self.robot.start(c)
        include = next(a for a in actions[0].execute(c) if type(a).__name__ == 'IncludeLaunchDescription')
        path = dict(include.launch_arguments)['description_file']
        driver = ET.fromstring(xacro.process_file(path, mappings=MODEL).toxml())
        moveit_params = evaluate_parameters(c, actions[1]._Node__parameters)
        moveit = ET.fromstring(moveit_params[0]['robot_description'])
        self.assertEqual(ET.tostring(driver), ET.tostring(moveit))
        self.assertIn('gripper_tcp', {l.attrib['name'] for l in moveit.findall('link')})
        semantic = ET.fromstring(moveit_params[1]['robot_description_semantic'])
        pairs = {frozenset((d.attrib['link1'], d.attrib['link2'])) for d in semantic.findall('disable_collisions')}
        self.assertIn(frozenset(('wrist_3_link', 'gripper_base_link')), pairs)
        self.assertIn(frozenset(('gripper_base_link', 'gripper_jaws_link')), pairs)
        planning = next(p for p in moveit_params if 'planning_pipelines' in p)

        def get(params, dotted):  # Launch evaluation may flatten nested names.
            if dotted in params:
                return params[dotted]
            value = params
            for key in dotted.split('.'):
                value = value[key]
            return value
        self.assertEqual(planning['default_planning_pipeline'], 'ompl')
        self.assertEqual(get(planning, 'ompl.ur_manipulator.default_planner_config'), 'RRTConnectkConfigDefault')
        if 'pilz_industrial_motion_planner' in planning['planning_pipelines']:
            self.assertEqual(get(planning, 'pilz_industrial_motion_planner.default_planner_config'), 'PTP')
            limits = next(p for p in moveit_params if any(k.startswith('robot_description_planning') for k in p))
            self.assertTrue(any('cartesian_limits' in k for k in limits) or
                            'cartesian_limits' in limits.get('robot_description_planning', {}))
        endpoint = evaluate_parameters(c, actions[2]._Node__parameters)[-1]
        self.assertEqual(endpoint['tcp_link'], 'gripper_tcp')
        self.assertIn('pc_case', endpoint['required_scene_objects'])
        self.assertIn('backplate', endpoint['required_scene_objects'])
        self.assertFalse(endpoint['execution_enabled'])

    def test_real_mode_rules(self):
        calibration = str(Path(get_package_share_directory('ur_description')) / 'config/ur5e/default_kinematics.yaml')
        real = dict(robot_mode='real', robot_ip='192.0.2.10', robot_calibration=calibration)
        actions = self.robot.start(self.context(**real))  # gripper + workcell allowed on the real arm
        c = self.context(**real)
        endpoint = evaluate_parameters(c, self.robot.start(c)[2]._Node__parameters)[-1]
        self.assertEqual(set(endpoint['required_scene_objects']), {'pc_case', 'backplate'})
        self.assertTrue(actions)
        self.robot.start(self.context(simulation_scene='true', **real))  # explicit opt-in allowed
        for bad in ({'end_effector': 'stub'}, {'velocity_scale': '0.8'}, {'execute': 'true'}):
            with self.assertRaises(ValueError):
                self.robot.start(self.context(**real, **bad))
        with self.assertRaises(ValueError):
            self.robot.start(self.context(end_effector='claw'))

    def test_velocity_override_is_node_specific_file(self):
        c = self.context(velocity_scale='0.5')
        params = self.robot.start(c)[2]._Node__parameters
        merged = {}
        for p in params:
            if type(p).__name__ == 'ParameterFile':
                path = Path(p.evaluate(c))
                if path.name.startswith('cablebot_motion_'):
                    content = yaml.safe_load(path.read_text())
                    # Node-specific key, so it beats node entries in pickup_config.
                    merged.update(content['motion_controller']['ros__parameters'])
        self.assertEqual(merged.get('velocity_scale'), 0.5)
        self.assertTrue(merged.get('payload_geometry_configured'))


class RepresentativePathGeometryTest(unittest.TestCase):
    def test_pick_points_tool_down_and_approach_above(self):
        grasp = rp.tool_pose_at_frame((0.3, -0.05, 0.02), (0, 0, 0, 1), [math.pi, 0, 0], (0, 0, 0))
        q = (grasp.orientation.x, grasp.orientation.y, grasp.orientation.z, grasp.orientation.w)
        for got, want in zip(axis(q, (0, 0, 1)), (0, 0, -1)):
            self.assertAlmostEqual(got, want)
        above = rp.offset_pose(grasp, (0, 0, -0.1))
        self.assertAlmostEqual(above.position.z, 0.12)
        self.assertAlmostEqual(above.position.x, 0.3)

    def test_port_alignment_puts_plug_tip_on_port_axis(self):
        port_q = rp.q_from_rpy(0, math.pi / 2, 0)  # default backplate: +z into the PC (+x world)
        port = (0.448, 0.33, 0.33)
        tip, standoff = 0.028, 0.04
        pose = rp.tool_pose_at_frame(port, port_q, [0, math.pi / 2, 0], (0, 0, -(standoff + tip)))
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        # Tool z (approach) points down, plug tip (-tool x) points into the port.
        for got, want in zip(axis(q, (0, 0, 1)), (0, 0, -1)):
            self.assertAlmostEqual(got, want, places=6)
        tip_direction = axis(q, (-1, 0, 0))
        for got, want in zip(tip_direction, axis(port_q, (0, 0, 1))):
            self.assertAlmostEqual(got, want, places=6)
        tip_point = [getattr(pose.position, k) + tip * d for k, d in zip('xyz', tip_direction)]
        self.assertAlmostEqual(tip_point[0], port[0] - standoff, places=6)
        self.assertAlmostEqual(tip_point[1], port[1], places=6)
        self.assertAlmostEqual(tip_point[2], port[2], places=6)

    def test_upward_port_rotates_tcp_and_plug_points_down(self):
        from cablebot_mission.geometry import port_tcp_pose
        port_q = rp.q_from_rpy(math.pi, 0, 0)  # backplate facing up: +z (insertion) down
        port = (0.425, 0.33, 0.10)
        tip = 0.028
        for height in (0.03, 0.005, -0.010):
            pose = port_tcp_pose(port, port_q, [0, math.pi / 2, 0], tip, height)
            q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
            down = axis(q, (-1, 0, 0))                       # plug tip direction
            for got, want in zip(down, (0, 0, -1)):
                self.assertAlmostEqual(got, want, places=6)
            self.assertAlmostEqual(axis(q, (0, 0, 1))[2], 0.0, places=6)  # tool z horizontal
            self.assertAlmostEqual(pose.position.z - tip, port[2] + height, places=6)
            self.assertAlmostEqual(pose.position.x, port[0], places=6)

    def test_stage_list(self):
        self.assertEqual(rp.STAGES[:3], ['home', 'approach', 'pick'])
        self.assertLess(rp.STAGES.index('move_to_pc'), rp.STAGES.index('align'))


if __name__ == '__main__':
    unittest.main()
