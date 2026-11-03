"""Construct Humble launch actions only; no robot connections or ROS nodes."""
import importlib.util
from pathlib import Path
import unittest
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters
from ament_index_python.packages import get_package_share_directory

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('robot', ROOT / 'src/cablebot_bringup/launch/robot_sim.launch.py')
robot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(robot)

class RealBringupTest(unittest.TestCase):
    def context(self, **overrides):
        c = LaunchContext()
        c.launch_configurations.update(robot_mode='real', robot_ip='192.0.2.10',
            robot_calibration=str(Path(get_package_share_directory('ur_description')) /
                                  'config/ur5e/default_kinematics.yaml'),
            pickup_config='', tcp_link='tool0', execute='false', scene_ready='false', launch_rviz='true')
        c.launch_configurations.update(overrides)
        return c

    def test_required_configuration(self):
        for overrides in ({'robot_ip': ''}, {'robot_calibration': ''},
                          {'execute': 'true'}, {'robot_mode': 'typo'}):
            with self.assertRaises(ValueError):
                robot.start(self.context(**overrides))

    def test_real_plan_only(self):
        c = self.context()
        actions = robot.start(c)
        include = next(a for a in actions[0].execute(c)
                       if type(a).__name__ == 'IncludeLaunchDescription')
        args = dict(include.launch_arguments)
        self.assertEqual(args['use_fake_hardware'], 'false')
        self.assertEqual(args['activate_joint_controller'], 'false')
        self.assertEqual(args['initial_joint_controller'], 'scaled_joint_trajectory_controller')
        self.assertEqual(args['kinematics_params_file'], c.launch_configurations['robot_calibration'])
        params = evaluate_parameters(c, actions[1]._Node__parameters)[-1]
        self.assertFalse(params['allow_trajectory_execution'])
        self.assertTrue(params['moveit_simple_controller_manager.scaled_joint_trajectory_controller.default'])
        self.assertFalse(params['trajectory_execution.execution_duration_monitoring'])
        self.assertEqual(args['headless_mode'], 'false')
        c = self.context(headless_mode='true')
        include = next(a for a in robot.start(c)[0].execute(c) if type(a).__name__ == 'IncludeLaunchDescription')
        self.assertEqual(dict(include.launch_arguments)['headless_mode'], 'true')

    def test_capture_preserves_mode_and_forces_execution_gates(self):
        spec = importlib.util.spec_from_file_location('capture', ROOT / 'src/cablebot_bringup/launch/capture.launch.py')
        capture = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(capture)
        include = capture.generate_launch_description().entities[0]
        args = dict(include.launch_arguments)
        self.assertNotIn('robot_mode', args)
        self.assertEqual(args['execute'], 'false')
        self.assertEqual(args['scene_ready'], 'false')
        self.assertEqual(args['launch_gripper'], 'false')
        self.assertEqual(args['gripper_mode'], 'disabled')

    def test_fake_default_controller(self):
        c = self.context(robot_mode='fake', robot_ip='', robot_calibration='')
        actions = robot.start(c)
        include = next(a for a in actions[0].execute(c)
                       if type(a).__name__ == 'IncludeLaunchDescription')
        args = dict(include.launch_arguments)
        self.assertEqual(args['use_fake_hardware'], 'true')
        self.assertEqual(args['initial_joint_controller'], 'joint_trajectory_controller')
        params = evaluate_parameters(c, actions[1]._Node__parameters)[-1]
        self.assertTrue(params['trajectory_execution.execution_duration_monitoring'])

if __name__ == '__main__':
    unittest.main()
