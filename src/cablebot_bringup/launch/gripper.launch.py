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
    # Serial mode: start the node again when it ends, so a Teensy that was unplugged, reset or in
    # its bootloader when the session started (or that drops out later) is picked up once it is
    # back, without restarting the whole session. Each new start selects the sensor mode again;
    # it never arms or moves the servo by itself.
    serial = LaunchConfiguration('gripper_mode').perform(context) == 'serial'
    return [Node(package='cablebot_gripper', executable='gripper_controller', output='screen',
                 respawn=serial, respawn_delay=3.0,
                 parameters=([config] if config else []) + [{
                     'mode': LaunchConfiguration('gripper_mode'),
                     'serial_device': LaunchConfiguration('gripper_serial'),
                 }])]
