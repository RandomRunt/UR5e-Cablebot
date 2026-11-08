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
        self.assertEqual(settings['launch_webcam'], 'false')
        nodes = module('perception').start(context)
        self.assertFalse(nodes[0].condition.evaluate(context))
        self.assertIsNone(nodes[1].condition)
        self.assertEqual(settings['gripper_mode'], 'disabled')
        self.assertEqual(settings['pickup_config'], str(path))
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
                'webcam_device': '/dev/video8', 'webcam_calibration': 'table.json',
                'launch_d435': False, 'd435_serial': '_123456',
            }}}))
            context = self.load(path, webcam_device='/dev/video4', execute='false')
            values = context.launch_configurations
            self.assertEqual(values['webcam_device'], '/dev/video4')
            self.assertEqual(values['webcam_calibration'], str(Path(directory) / 'table.json'))
            self.assertEqual(values['launch_d435'], 'false')
            self.assertEqual(values['d435_serial'], '_123456')

    def test_unknown_setting_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.yaml'
            path.write_text('bringup:\n  ros__parameters:\n    webcm_device: /dev/video0\n')
            with self.assertRaisesRegex(ValueError, 'webcm_device'):
                self.load(path)


if __name__ == '__main__':
    unittest.main()
