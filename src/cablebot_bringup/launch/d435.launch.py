"""Real D435 through the librealsense-backed ROS wrapper; depth aligned to RGB."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('d435_serial', default_value=''),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
            launch_arguments={
                'camera_namespace': 'camera', 'camera_name': 'camera',
                'serial_no': LaunchConfiguration('d435_serial'),
                'enable_color': 'true', 'enable_depth': 'true',
                'align_depth.enable': 'true', 'enable_sync': 'true',
            }.items()),
    ])
