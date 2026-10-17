"""Use the SAME robot/SRDF/kinematics files as the running MoveIt server."""
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    # Accept expanded URDF/SRDF files, avoiding a second inconsistent Xacro invocation.
    with open(value('urdf')) as file: urdf = file.read()
    with open(value('srdf')) as file: srdf = file.read()
    with open(value('kinematics')) as file: kinematics = yaml.safe_load(file)
    if 'robot_description_kinematics' in kinematics:
        kinematics = kinematics['robot_description_kinematics']
    params = dict(robot_description=urdf, robot_description_semantic=srdf,
                  robot_description_kinematics=kinematics,
                  frame=value('frame'), tcp_link=value('tcp_link'),
                  execution_enabled=value('execute').lower()=='true',
                  scene_ready=value('scene_ready').lower()=='true')
    configs = [params]
    if value('config'): configs.append(os.path.abspath(value('config')))
    return [Node(package='manipulation_pkg', executable='motion_controller',
                 output='screen', parameters=configs)]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('urdf', description='Expanded robot URDF including real gripper/TCP'),
        DeclareLaunchArgument('srdf', description='Matching expanded MoveIt SRDF'),
        DeclareLaunchArgument('kinematics', description='Matching kinematics YAML'),
        DeclareLaunchArgument('frame', default_value='base_link'),
        DeclareLaunchArgument('tcp_link', default_value='gripper_tcp'),
        DeclareLaunchArgument('execute', default_value='false'),
        DeclareLaunchArgument('scene_ready', default_value='false'),
        DeclareLaunchArgument('config', default_value=''),
        OpaqueFunction(function=start),
    ])
