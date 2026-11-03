"""Real D435 through the librealsense-backed ROS wrapper; depth aligned to RGB."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('d435_serial', default_value=''),
        # 'width,height,fps'; 0,0,0 = driver default. On a USB 2 link use 640,480,15
        # (colour) and 480,270,15 (depth): the defaults need USB 3 bandwidth.
        DeclareLaunchArgument('d435_color_profile', default_value='0,0,0'),
        DeclareLaunchArgument('d435_depth_profile', default_value='0,0,0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
            launch_arguments={
                'camera_namespace': 'camera', 'camera_name': 'camera',
                'serial_no': LaunchConfiguration('d435_serial'),
                'rgb_camera.color_profile': LaunchConfiguration('d435_color_profile'),
                'depth_module.depth_profile': LaunchConfiguration('d435_depth_profile'),
                'enable_color': 'true', 'enable_depth': 'true',
                'align_depth.enable': 'true', 'enable_sync': 'true',
            }.items()),
    ])
