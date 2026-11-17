"""D435 scene perception. The camera pose comes from the robot model's TF.

perception_detector: geometric (depth/colour only) or yolo (the YOLO node finds cable and
port types and positions; cable_pose_estimator converts them to base_link). The YOLO node
runs with yolo_python_path prepended to PYTHONPATH, so ultralytics/torch stay out of the
system Python; leave it empty if they are installed system-wide.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_YOLO_PATH = '~/.local/share/cablebot_yolo'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pickup_config', default_value=''),
        DeclareLaunchArgument('perception_detector', default_value='geometric'),
        DeclareLaunchArgument('yolo_python_path', default_value=DEFAULT_YOLO_PATH),
        DeclareLaunchArgument('launch_yolo_node', default_value='true',
                              description='false: something else publishes /yolo/* (simulation stand-in)'),
        OpaqueFunction(function=start),
    ])


def start(context):
    config = LaunchConfiguration('pickup_config').perform(context)
    detector = LaunchConfiguration('perception_detector').perform(context)
    if detector not in ('geometric', 'yolo'):
        raise ValueError('perception_detector must be geometric or yolo')
    files = [config] if config else []
    actions = [Node(package='cablebot_perception', executable='cable_pose_estimator', output='screen',
                    parameters=files + [{'detector': detector}])]
    if detector == 'yolo' and LaunchConfiguration('launch_yolo_node').perform(context).lower() == 'true':
        path = os.path.expanduser(LaunchConfiguration('yolo_python_path').perform(context))
        env = {}
        if path:
            if not os.path.isdir(path):
                raise ValueError(f'yolo_python_path {path} does not exist; install ultralytics there '
                                 '(docs/PICKUP_TESTING.md) or pass yolo_python_path:= (empty for system-wide)')
            env['PYTHONPATH'] = path + os.pathsep + os.environ.get('PYTHONPATH', '')
        actions.append(Node(package='cablebot_perception', executable='yolo_detector', output='screen',
                            parameters=files, additional_env=env))
    return actions
