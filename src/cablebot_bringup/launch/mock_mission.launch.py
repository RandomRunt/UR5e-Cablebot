from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='cablebot_mission', executable='mission_controller', output='screen',
             parameters=[{'pickup_orientation_calibrated':True}]),
        Node(package='cablebot_bringup', executable='mock_backend', output='screen'),
        Node(package='cablebot_gripper', executable='gripper_controller', output='screen', parameters=[{'mode':'mock'}]),
    ])
