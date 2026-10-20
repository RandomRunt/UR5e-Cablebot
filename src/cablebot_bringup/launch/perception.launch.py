"""Camera consumers. No placeholder camera-to-robot transform is supplied."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('webcam_calibration', default_value=''),
        DeclareLaunchArgument('pickup_config', default_value=''),
        # Omit empty parameter filenames; a shared YAML can configure both nodes.
        OpaqueFunction(function=start),
    ])


def start(context):
    config = LaunchConfiguration('pickup_config').perform(context)
    common = [config] if config else []
    return [
        Node(package='port_perception_pkg', executable='port_locator', output='screen',
             parameters=common + [{'calibration_file': LaunchConfiguration('webcam_calibration')}]),
        Node(package='cable_perception_pkg', executable='cable_pose_estimator', output='screen',
             parameters=common),
    ]
