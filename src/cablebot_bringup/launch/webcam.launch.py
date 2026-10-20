"""Real USB webcam through the Humble V4L2 driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    return [Node(package='v4l2_camera', executable='v4l2_camera_node',
                 name='webcam', namespace='webcam', output='screen', parameters=[{
                     'video_device': value('webcam_device'), 'output_encoding': 'rgb8',
                     'image_size': [int(value('webcam_width')), int(value('webcam_height'))],
                 }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('webcam_device', default_value='/dev/video0'),
        DeclareLaunchArgument('webcam_width', default_value='640'),
        DeclareLaunchArgument('webcam_height', default_value='480'),
        OpaqueFunction(function=start),
    ])
