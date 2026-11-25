"""Check CLI argument forwarding with a fake ros2 executable; starts no ROS nodes."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CliRouting(unittest.TestCase):
    def route(self, *args):
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'ros2'
            fake.write_text('#!/bin/bash\nprintf "%s\\0" "$@"\n')
            fake.chmod(0o755)
            environment = dict(os.environ, PATH=directory + ':' + os.environ['PATH'],
                               CABLEBOT_ROOT=str(ROOT))
            # Bypass environment sourcing only: exercise the real dispatch script.
            command = 'source() { :; }; export -f source; exec bash scripts/cablebot.sh "$@"'
            result = subprocess.run(['bash', '-c', command, 'routing-test', *args],
                                    cwd=ROOT, env=environment, check=True, capture_output=True)
            return result.stdout.decode().rstrip('\0').split('\0')

    def test_sim_defaults_disable_physical_subsystems(self):
        args = self.route('sim', 'bringup_config:=/tmp/local-real.yaml')
        self.assertEqual(args[:3], ['launch', 'cablebot_bringup', 'pickup.launch.py'])
        values = dict(arg.split(':=', 1) for arg in args[3:] if ':=' in arg)
        self.assertEqual(values['robot_mode'], 'fake')
        self.assertEqual(values['launch_robot'], 'true')
        self.assertEqual(values['launch_rviz'], 'true')
        for name in ('d435', 'perception', 'gripper', 'mission'):
            self.assertEqual(values['launch_' + name], 'false')
        for name in ('execute', 'scene_ready', 'end_effector_stub'):
            self.assertEqual(values[name], 'false')
        self.assertEqual(values['simulation_scene'], 'true')
        self.assertEqual(values['tcp_link'], 'auto')
        self.assertEqual(values['end_effector'], 'gripper')
        self.assertEqual(values['workcell'], 'true')

    def test_sim_forwards_explicit_simulation_options(self):
        args = self.route('sim', 'end_effector_stub:=true', 'tcp_link:=gripper_tcp',
                          'launch_rviz:=false', 'execute:=true', 'scene_ready:=true')
        values = dict(arg.split(':=', 1) for arg in args[3:] if ':=' in arg)
        self.assertEqual(values['end_effector_stub'], 'true')
        self.assertEqual(values['tcp_link'], 'gripper_tcp')
        self.assertEqual(values['launch_rviz'], 'false')
        self.assertEqual(values['execute'], 'true')
        self.assertEqual(values['robot_mode'], 'fake')
        args = self.route('sim', 'simulation_scene:=false')
        values = dict(arg.split(':=', 1) for arg in args[3:] if ':=' in arg)
        self.assertEqual(values['simulation_scene'], 'false')

    def test_sim_rejects_physical_subsystems(self):
        for option in ('robot_mode:=real', 'launch_robot:=false', 'launch_d435:=true', 'launch_perception:=true',
                       'launch_gripper:=true', 'launch_mission:=true'):
            with self.subTest(option=option):
                with self.assertRaises(subprocess.CalledProcessError) as error:
                    self.route('sim', option)
                self.assertEqual(error.exception.returncode, 2)
                self.assertIn(b'sim requires fake hardware', error.exception.stderr)

    def test_webcam_commands_are_gone(self):
        script = (ROOT / 'scripts/cablebot.sh').read_text()
        self.assertNotIn('webcam', script)
        self.assertNotIn('port_locator', script)

    def test_run_commands_choose_their_mode_and_real_run_keeps_its_checks(self):
        cli = (ROOT / 'scripts/cablebot.sh').read_text()
        self.assertIn('run_mission.sh" sim "$@"', cli)
        self.assertIn('run_mission.sh" real "$@"', cli)
        script = (ROOT / 'scripts/run_mission.sh').read_text()
        for needed in ('setting_true pickup_orientation_calibrated', 'setting_true payload_geometry_configured',
                       'ask_run', '/motion/stop', 'speed=0.1'):
            self.assertIn(needed, script)
        # The gates stay the operator's: the script must not assert them itself.
        self.assertNotIn('pickup_orientation_calibrated:=true', script)
        self.assertNotIn('payload_geometry_configured:=true', script)

    def test_sim_mission_is_fake_with_rendered_camera(self):
        args = self.route('sim-mission', 'sim_scene:=0.3,0.2,10,0.5,0.3,20')
        for expected in ('robot_mode:=fake', 'launch_d435:=false', 'launch_sim_camera:=true', 'gripper_mode:=mock',
                         'launch_perception:=true', 'launch_mission:=true', 'sim_scene:=0.3,0.2,10,0.5,0.3,20'):
            self.assertIn(expected, args)

    def test_renamed_nodes(self):
        for command, package, executable in [
                ('depth', 'cablebot_perception', 'cable_pose_estimator'),
                ('gripper-mock', 'cablebot_gripper', 'gripper_controller'),
                ('gripper-serial', 'cablebot_gripper', 'gripper_controller')]:
            with self.subTest(command=command):
                args = self.route(command, '-p', 'timeout:=2.0')
                self.assertEqual(args[:3], ['run', package, executable])
                self.assertEqual(args[-2:], ['-p', 'timeout:=2.0'])

    def test_launch_shortcuts(self):
        for command, filename in [('pickup', 'pickup'), ('capture', 'capture'),
                                  ('mock', 'mock_mission'), ('motion', 'motion'),
                                  ('mission', 'mission'), ('web', 'web')]:
            with self.subTest(command=command):
                args = self.route(command, 'launch_rviz:=false')
                self.assertEqual(args[:3], ['launch', 'cablebot_bringup', filename + '.launch.py'])
                self.assertEqual(args[-1], 'launch_rviz:=false')
        self.assertIn('mock:=false', self.route('mission'))

    def test_high_level_gripper_commands(self):
        for command in ('open', 'close', 'home'):
            args = self.route('gripper-' + command)
            self.assertEqual(args[:4], ['service', 'call', '/gripper/control',
                                       'cablebot_interfaces/srv/GripperControl'])
            self.assertEqual(args[-1], '{command: ' + command.upper() + '}')
        self.assertEqual(self.route('gripper-stop')[2], '/gripper/stop')
        self.assertEqual(self.route('gripper-rearm')[2], '/gripper/rearm')
        self.assertEqual(self.route('gripper-telemetry'), ['topic', 'echo', '/gripper/telemetry'])

    def test_home_and_representative_path(self):
        args = self.route('home')
        self.assertEqual(args[:4], ['service', 'call', '/motion/named',
                                    'cablebot_interfaces/srv/MoveToNamed'])
        self.assertIn('execute: false', args[-1])
        self.assertIn('execute: true', self.route('home-move')[-1])
        self.assertEqual(self.route('demo', '-p', 'execute:=true'),
                         ['run', 'cablebot_mission', 'representative_path', '--ros-args',
                          '-p', 'execute:=true'])

    def test_plan_keeps_execution_disabled(self):
        args = self.route('plan', '0.4', '0.1', '0.35')
        self.assertEqual(args[:3], ['service', 'call', '/motion/move'])
        self.assertIn('execute: false', args[-1])
        self.assertIn('cartesian: false', args[-1])


if __name__ == '__main__':
    unittest.main()
