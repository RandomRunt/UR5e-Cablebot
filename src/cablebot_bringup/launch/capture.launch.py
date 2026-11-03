"""Camera/perception/mission capture with configured robot mode and no execution."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('cablebot_bringup'), 'launch', 'pickup.launch.py'])),
            launch_arguments={'execute': 'false', 'scene_ready': 'false',
                              'launch_gripper': 'false', 'gripper_mode': 'disabled'}.items()),
    ])
