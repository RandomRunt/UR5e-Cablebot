"""Real USB webcam through the Humble V4L2 driver."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    # Configure stable /dev/v4l/by-id/... names, but hand the driver the real
    # /dev/videoN: v4l2_camera 0.6.2 fails ("Failed mapping device memory") on
    # by-id symlinks such as the LifeCam's, which contain non-ASCII characters.
    device = os.path.realpath(value('webcam_device'))
    return [Node(package='v4l2_camera', executable='v4l2_camera_node',
                 name='webcam', namespace='webcam', output='screen', parameters=[{
                     'video_device': device, 'output_encoding': 'rgb8',
                     'image_size': [int(value('webcam_width')), int(value('webcam_height'))],
                 }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('webcam_device', default_value='/dev/video0'),
        DeclareLaunchArgument('webcam_width', default_value='640'),
        DeclareLaunchArgument('webcam_height', default_value='480'),
        OpaqueFunction(function=start),
    ])
