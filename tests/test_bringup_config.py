"""Humble launch configuration checks; starts no ROS nodes or hardware."""
import importlib.util
import tempfile
import unittest
from pathlib import Path

import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.utilities import evaluate_parameters

ROOT = Path(__file__).resolve().parents[1]


def module(name):
    spec = importlib.util.spec_from_file_location(
        name, ROOT / 'src/cablebot_bringup/launch' / (name + '.launch.py'))
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


class BringupConfigTest(unittest.TestCase):
    def load(self, path, **overrides):
        context = LaunchContext()
        context.launch_configurations.update(bringup_config=str(path), **overrides)
        actions = module('pickup').start(context)
        for action in actions:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        return context

    def test_defaults_and_node_file(self):
        path = ROOT / 'src/cablebot_bringup/config/bringup.yaml'
        context = self.load(path)
        settings = context.launch_configurations
        self.assertEqual(settings['execute'], 'false')
        self.assertEqual(settings['gripper_mode'], 'disabled')
        self.assertEqual(settings['pickup_config'], str(path))
        config = yaml.safe_load(path.read_text())
        gripper = config['gripper_controller']['ros__parameters']
        self.assertFalse(gripper['command_enabled'])
        self.assertTrue(gripper['use_fsr'])
        self.assertTrue(gripper['require_force_contact'])
        self.assertEqual(config['mission_controller']['ros__parameters']['gripper_interface'], 'action')
        # Exercise the actual ROS parameter-file parser, including the bringup block.
        from rclpy.context import Context
        ros_context = Context()
        ros_context.init(args=['--ros-args', '--params-file', str(path)])
        ros_context.shutdown()
        nodes = module('gripper').start(context)
        evaluated = evaluate_parameters(context, nodes[0]._Node__parameters)
        self.assertEqual(evaluated[-1]['mode'], 'disabled')

    def test_override_and_relative_paths(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'local.yaml'
            path.write_text(yaml.safe_dump({'bringup': {'ros__parameters': {
                'gripper_serial': '/dev/ttyUSB8', 'gripper_config': 'tool.yaml',
                'launch_d435': False, 'd435_serial': '_123456', 'd435_color_profile': '640,480,15',
            }}}))
            context = self.load(path, gripper_serial='/dev/ttyUSB4', execute='false')
            values = context.launch_configurations
            self.assertEqual(values['gripper_serial'], '/dev/ttyUSB4')
            self.assertEqual(values['gripper_config'], str(Path(directory) / 'tool.yaml'))
            self.assertEqual(values['launch_d435'], 'false')
            self.assertEqual(values['d435_color_profile'], '640,480,15')
            self.assertEqual(values['d435_depth_profile'], '0,0,0')
            self.assertEqual(values['d435_serial'], '_123456')

    def test_yolo_backend_is_forwarded_without_changing_motion_gates(self):
        path = ROOT / 'src/cablebot_bringup/config/bringup.yaml'
        context = self.load(path, perception_backend='yolo')
        self.assertEqual(context.launch_configurations['execute'], 'false')
        self.assertEqual(context.launch_configurations['scene_ready'], 'false')
        node = module('perception').start(context)[0]
        values = evaluate_parameters(context, node._Node__parameters)
        self.assertEqual(values[-1]['detection_backend'], 'yolo')

    def test_rendered_camera_refused_with_real_robot(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'real.yaml'
            path.write_text(yaml.safe_dump({'bringup': {'ros__parameters': {'launch_sim_camera': True}}}))
            with self.assertRaisesRegex(ValueError, 'simulation only'):
                self.load(path, robot_mode='real')

    def test_fake_yolo_refused_with_real_robot(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'real.yaml'
            path.write_text(yaml.safe_dump({'bringup': {'ros__parameters': {'sim_fake_yolo': True}}}))
            with self.assertRaisesRegex(ValueError, 'simulation only'):
                self.load(path, robot_mode='real')

    def test_unknown_setting_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.yaml'
            path.write_text('bringup:\n  ros__parameters:\n    webcam_device: /dev/video0\n')
            with self.assertRaisesRegex(ValueError, 'webcam_device'):
                self.load(path)


if __name__ == '__main__':
    unittest.main()
