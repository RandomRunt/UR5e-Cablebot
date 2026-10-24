"""Mission only, or mission plus isolated synthetic hardware/perception."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    mock = LaunchConfiguration('mock')
    return LaunchDescription([
        DeclareLaunchArgument('mock', default_value='true'),
        DeclareLaunchArgument('pickup_orientation_calibrated', default_value='false'),
        DeclareLaunchArgument('tcp_z_offset', default_value='0.0'),
        DeclareLaunchArgument('pickup_config', default_value=''),
        OpaqueFunction(function=start_mission),
        Node(package='cablebot_bringup', executable='mock_backend', output='screen', condition=IfCondition(mock)),
        Node(package='cablebot_gripper', executable='gripper_controller', output='screen',
             parameters=[{'mode':'mock'}], condition=IfCondition(mock)),
    ])


def start_mission(context):
    config = LaunchConfiguration('pickup_config').perform(context)
    return [Node(package='cablebot_mission', executable='mission_controller', output='screen',
                 parameters=([config] if config else []) + [{
                     'pickup_orientation_calibrated': ParameterValue(
                         LaunchConfiguration('pickup_orientation_calibrated'), value_type=bool),
                     'tcp_z_offset': ParameterValue(LaunchConfiguration('tcp_z_offset'), value_type=float),
                 }])]
