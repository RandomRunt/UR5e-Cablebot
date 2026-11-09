"""SIMULATION ONLY: rendered D435 colour and depth for the fake robot."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim_scene', default_value='0.25,0.25,0.0,0.475,0.30,90.0',
                              description='cable x,y,yaw_deg,box x,y,yaw_deg'),
        DeclareLaunchArgument('sim_cable_type', default_value='usb_a'),
        Node(package='cablebot_bringup', executable='sim_d435', output='screen',
             parameters=[{'scene': LaunchConfiguration('sim_scene'),
                          'cable_type': LaunchConfiguration('sim_cable_type')}]),
    ])
