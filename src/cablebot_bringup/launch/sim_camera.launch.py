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
        DeclareLaunchArgument('sim_extra_cables', default_value='',
                              description='more cables: x,y,yaw_deg,type per cable, comma separated'),
        DeclareLaunchArgument('sim_fake_yolo', default_value='false',
                              description='also publish ground-truth /yolo/* detections (stand-in for YOLO)'),
        Node(package='cablebot_bringup', executable='sim_d435', output='screen',
             parameters=[{'scene': LaunchConfiguration('sim_scene'),
                          'cable_type': LaunchConfiguration('sim_cable_type'),
                          'extra_cables': LaunchConfiguration('sim_extra_cables'),
                          'fake_yolo': LaunchConfiguration('sim_fake_yolo')}]),
    ])
