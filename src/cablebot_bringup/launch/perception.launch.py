"""D435 scene perception. The camera pose comes from the robot model's TF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pickup_config', default_value=''),
        DeclareLaunchArgument('perception_backend', default_value='geometric', choices=['geometric', 'yolo']),
        OpaqueFunction(function=start),
    ])


def start(context):
    config = LaunchConfiguration('pickup_config').perform(context)
    return [Node(package='cablebot_perception', executable='cable_pose_estimator', output='screen',
                 parameters=([config] if config else []) + [
                     {'detection_backend': LaunchConfiguration('perception_backend')}])]
