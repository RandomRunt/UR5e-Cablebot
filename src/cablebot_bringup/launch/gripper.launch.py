"""Disabled unless mock or serial operation is explicitly selected."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gripper_mode', default_value='disabled',
                              choices=['disabled', 'mock', 'serial']),
        DeclareLaunchArgument('gripper_serial', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('pickup_config', default_value=''),
        OpaqueFunction(function=start),
    ])


def start(context):
    config = LaunchConfiguration('pickup_config').perform(context)
    return [Node(package='gripper_control_pkg', executable='gripper_controller', output='screen',
                 parameters=([config] if config else []) + [{
                     'mode': LaunchConfiguration('gripper_mode'),
                     'serial_device': LaunchConfiguration('gripper_serial'),
                 }])]
