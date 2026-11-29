"""One entrypoint for the D435, perception, mission and selectable UR5e/MoveIt/RViz.

No mission goal is submitted. No synthetic observations or camera TF are injected.
Disable individual groups when running their child launch files independently.
"""
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def defaults_or_cli(context, name, defaults):
    return LaunchConfiguration(name, default=defaults[name]).perform(context).lower()


def start(context):
    defaults = {
        'robot_mode': 'fake', 'robot_ip': '', 'robot_calibration': '',
        'launch_robot': 'true', 'launch_d435': 'true', 'launch_sim_camera': 'false',
        'launch_perception': 'true', 'launch_gripper': 'true', 'launch_mission': 'true',
        'simulation_scene': 'auto', 'end_effector_stub': 'false',
        'end_effector': 'gripper', 'workcell': 'true', 'static_port_box': 'true', 'gripper_config': '', 'workcell_config': '',
        'launch_rviz': 'true', 'sim_scene': '0.25,0.25,0.0,0.475,0.30,90.0', 'sim_cable_type': 'usb_a', 'sim_extra_cables': '',
        'sim_fake_yolo': 'false', 'perception_detector': 'geometric', 'yolo_python_path': '~/.local/share/cablebot_yolo',
        'd435_serial': '', 'd435_color_profile': '0,0,0', 'd435_depth_profile': '0,0,0',
        'gripper_mode': 'disabled', 'gripper_serial': '/dev/ttyACM0',
        'pickup_config': '', 'tcp_link': 'auto', 'execute': 'false',
        'scene_ready': 'false', 'pickup_orientation_calibrated': 'false', 'tcp_z_offset': '0.0',
        'velocity_scale': '', 'headless_mode': 'false',
    }
    filename = os.path.abspath(LaunchConfiguration('bringup_config').perform(context))
    with open(filename) as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or not isinstance(config.get('bringup'), dict):
        raise ValueError('bringup_config must contain bringup: ros__parameters: settings')
    settings = config['bringup'].get('ros__parameters')
    if not isinstance(settings, dict):
        raise ValueError('bringup.ros__parameters must be a mapping')
    unknown = set(settings) - set(defaults)
    if unknown:
        raise ValueError('Unknown bringup settings: ' + ', '.join(sorted(unknown)))
    for name, setting in settings.items():
        if not isinstance(setting, (str, bool, int, float)):
            raise ValueError('Bringup setting must be a scalar: ' + name)
        defaults[name] = str(setting).lower() if isinstance(setting, bool) else str(setting)
    # This same ROS parameter file supplies per-node settings to the children.
    if not defaults['pickup_config']:
        defaults['pickup_config'] = filename
    for name in ('pickup_config', 'robot_calibration', 'gripper_config', 'workcell_config'):
        if defaults[name] and not os.path.isabs(defaults[name]):
            defaults[name] = os.path.join(os.path.dirname(filename), defaults[name])
    # The rendered camera may only ever feed a fake robot.
    mode = LaunchConfiguration('robot_mode', default=defaults['robot_mode']).perform(context)
    wanted = LaunchConfiguration('launch_sim_camera', default=defaults['launch_sim_camera']).perform(context)
    if mode == 'real' and wanted.lower() == 'true':
        raise ValueError('launch_sim_camera is simulation only; it cannot run with robot_mode:=real')
    if mode == 'real' and defaults_or_cli(context, 'sim_fake_yolo', defaults) == 'true':
        raise ValueError('sim_fake_yolo is simulation only; it cannot run with robot_mode:=real')
    # DeclareLaunchArgument preserves an already supplied command-line value.
    actions = [DeclareLaunchArgument(name, default_value=default) for name, default in defaults.items()]
    for group, filename, arguments in [
        ('robot', 'robot_sim', ['robot_mode', 'robot_ip', 'robot_calibration', 'launch_rviz', 'pickup_config', 'tcp_link', 'execute', 'scene_ready', 'simulation_scene', 'end_effector_stub',
                              'end_effector', 'workcell', 'static_port_box', 'gripper_config', 'workcell_config',
                              'velocity_scale', 'headless_mode']),
        ('d435', 'd435', ['d435_serial', 'd435_color_profile', 'd435_depth_profile']),
        ('sim_camera', 'sim_camera', ['sim_scene', 'sim_cable_type', 'sim_extra_cables', 'sim_fake_yolo']),
        ('perception', 'perception', ['pickup_config', 'perception_detector', 'yolo_python_path']),
        ('gripper', 'gripper', ['gripper_mode', 'gripper_serial', 'pickup_config']),
        ('mission', 'mission', ['pickup_config', 'pickup_orientation_calibrated', 'tcp_z_offset']),
    ]:
        forwarded = {name: LaunchConfiguration(name) for name in arguments}
        if group == 'mission':
            forwarded['mock'] = 'false'
        if group == 'perception':
            # The simulated YOLO stand-in replaces the real YOLO node.
            forwarded['launch_yolo_node'] = 'false' if defaults_or_cli(context, 'sim_fake_yolo', defaults) == 'true' else 'true'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cablebot_bringup'), 'launch', filename + '.launch.py'])),
            condition=IfCondition(LaunchConfiguration('launch_' + group)),
            launch_arguments=forwarded.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bringup_config', default_value=PathJoinSubstitution([
            FindPackageShare('cablebot_bringup'), 'config', 'bringup.yaml'])),
        OpaqueFunction(function=start),
    ])
