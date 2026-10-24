"""UR5e fake or explicitly selected real hardware, MoveIt and RViz.

All three MoveIt clients use the same expanded model. Wall time is intentional:
fake ros2_control hardware does not publish /clock.
"""
import os
import xml.etree.ElementTree as ET
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    share = get_package_share_directory
    mode = value('robot_mode')
    if mode not in ('fake', 'real'):
        raise ValueError('robot_mode must be fake or real')
    real = mode == 'real'
    # Context defaults also support older direct launch-construction callers.
    scene_option = context.launch_configurations.get('simulation_scene', 'auto')
    stub_option = context.launch_configurations.get('end_effector_stub', 'false')
    if scene_option not in ('auto', 'true', 'false') or stub_option not in ('true', 'false'):
        raise ValueError('Invalid simulation_scene/end_effector_stub option')
    simulation = not real if scene_option == 'auto' else scene_option == 'true'
    stub = stub_option == 'true'
    if real and (simulation or stub):
        raise ValueError('Reference scene and end-effector stub are simulation-only')
    if stub and not simulation:
        raise ValueError('end_effector_stub requires simulation_scene')
    calibration = value('robot_calibration')
    if real:
        if not value('robot_ip').strip():
            raise ValueError('robot_mode=real requires robot_ip')
        if not calibration or not os.path.isfile(calibration):
            raise ValueError('robot_mode=real requires an extracted robot_calibration YAML file')
    controller = 'scaled_joint_trajectory_controller' if real else 'joint_trajectory_controller'
    execution = value('execute').lower() == 'true'
    scene_ready = value('scene_ready').lower() == 'true'
    if real and execution and not scene_ready:
        raise ValueError('Real execution requires scene_ready=true')
    driver_args = {'ur_type': 'ur5e', 'robot_ip': value('robot_ip') if real else '192.0.2.1',
                   'use_fake_hardware': 'false' if real else 'true', 'launch_rviz': 'false',
                   'initial_joint_controller': controller, 'headless_mode': 'false',
                   'activate_joint_controller': 'true' if (not real or execution) else 'false'}
    model_args = {'name': 'ur', 'ur_type': 'ur5e',
                  'use_fake_hardware': 'false' if real else 'true', 'safety_limits': 'true'}
    if real:
        driver_args['kinematics_params_file'] = calibration
        model_args['kinematics_params'] = calibration
    ur = share('ur_description')
    moveit = share('ur_moveit_config')

    def load(name):
        with open(os.path.join(moveit, 'config', name)) as stream:
            return yaml.safe_load(stream)

    description_file = os.path.join(ur, 'urdf', 'ur.urdf.xacro')
    scene_nodes = []
    required_objects = []
    if simulation:
        description = share('cablebot_description')
        filename = 'cablebot_sim_stub.urdf.xacro' if stub else 'cablebot_sim.urdf.xacro'
        description_file = os.path.join(description, 'urdf', filename)
        # Absolute description file keeps upstream UR config/calibration ownership.
        driver_args['description_file'] = description_file
        scene_file = os.path.join(description, 'config', 'simulation_scene.yaml')
        with open(scene_file) as stream:
            required_objects = [item['id'] for item in yaml.safe_load(stream)['objects']]
        scene_nodes = [Node(package='cablebot_bringup', executable='simulation_scene',
                            output='screen', parameters=[{'scene_file': scene_file}])]
    robot = {'robot_description': xacro.process_file(
        description_file, mappings=model_args).toxml()}
    semantic_xml = xacro.process_file(
        os.path.join(moveit, 'srdf', 'ur.srdf.xacro'), mappings={'name': 'ur'}).toxml()
    if stub:
        semantic_root = ET.fromstring(semantic_xml)
        # tool0/flange are zero-geometry fixed frames: the physical mounting
        # neighbour is wrist_3_link. Exclude this contact pair only.
        ET.SubElement(semantic_root, 'disable_collisions', link1='wrist_3_link',
                      link2='end_effector_stub_link', reason='Adjacent')
        semantic_xml = ET.tostring(semantic_root, encoding='unicode')
    semantic = {'robot_description_semantic': semantic_xml}
    kinematics = load('kinematics.yaml')
    # Humble UR releases ship either a parameter-file wrapper or a bare mapping.
    if '/**' in kinematics:
        kinematics = kinematics['/**']['ros__parameters']
    kinematics = kinematics.get('robot_description_kinematics', kinematics)
    models = [robot, semantic, {'robot_description_kinematics': kinematics},
              {'robot_description_planning': load('joint_limits.yaml')}, {'use_sim_time': False}]
    pipeline = {'planning_plugin': 'ompl_interface/OMPLPlanner',
                'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                                    'default_planner_request_adapters/FixWorkspaceBounds '
                                    'default_planner_request_adapters/FixStartStateBounds '
                                    'default_planner_request_adapters/FixStartStateCollision '
                                    'default_planner_request_adapters/FixStartStatePathConstraints',
                'start_state_max_bounds_error': 0.1}
    pipeline.update(load('ompl_planning.yaml'))
    planning = {'move_group': pipeline}
    controllers = load('controllers.yaml')
    controllers['scaled_joint_trajectory_controller']['default'] = real
    controllers['joint_trajectory_controller']['default'] = not real
    config = [value('pickup_config')] if value('pickup_config') else []
    return [
        # Keep upstream launch arguments (especially launch_rviz=false) local.
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            share('ur_robot_driver'), 'launch', 'ur_control.launch.py')),
            launch_arguments=driver_args.items())]),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=models + [planning, {
                 'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
                 'moveit_simple_controller_manager': controllers,
                 'moveit_manage_controllers': False,
                 'allow_trajectory_execution': execution if real else True,
                 'publish_robot_description_semantic': True,
                 'publish_planning_scene': True, 'publish_geometry_updates': True,
                 'publish_state_updates': True, 'publish_transforms_updates': True,
                 'trajectory_execution.allowed_execution_duration_scaling': 1.2,
                 'trajectory_execution.allowed_goal_duration_margin': 0.5,
                 'trajectory_execution.allowed_start_tolerance': 0.01,
             }]),
        Node(package='cablebot_motion', executable='motion_controller', output='screen',
             parameters=models + config + [{
                 'tcp_link': value('tcp_link'),
                 'execution_enabled': value('execute').lower() == 'true',
                 'scene_ready': value('scene_ready').lower() == 'true',
                 **({'required_scene_objects': required_objects} if simulation else {}),
             }]),
        Node(package='rviz2', executable='rviz2', name='rviz2_moveit', output='screen',
             condition=IfCondition(LaunchConfiguration('launch_rviz')),
             arguments=['-d', os.path.join(share('cablebot_bringup'), 'config', 'cablebot_sim.rviz')],
             parameters=models + [planning]),
    ] + scene_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_mode', default_value='fake', choices=['fake', 'real']),
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('robot_calibration', default_value=''),
        DeclareLaunchArgument('pickup_config', default_value=''),
        DeclareLaunchArgument('tcp_link', default_value='tool0',
                              description='Upstream empty-arm model only; not a measured gripper TCP'),
        DeclareLaunchArgument('execute', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('scene_ready', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('simulation_scene', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('end_effector_stub', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
