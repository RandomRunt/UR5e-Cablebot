"""UR5e fake or explicitly selected real hardware, MoveIt and RViz.

All three MoveIt clients use the same expanded model (UR5e + Cablebot gripper +
PC/backplate/port/cable frames). The UR driver's robot_state_publisher receives
the identical description through a generated xacro wrapper, so TF, MoveIt and
RViz agree. Wall time is intentional: fake ros2_control hardware does not
publish /clock.
"""
import os
import sys
import tempfile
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

try:
    from cablebot_bringup.simulation_scene import object_ids as scene_object_ids
except ImportError:  # Source-tree tests import the launch file directly.
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from cablebot_bringup.simulation_scene import object_ids as scene_object_ids


def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    share = get_package_share_directory
    mode = value('robot_mode')
    if mode not in ('fake', 'real'):
        raise ValueError('robot_mode must be fake or real')
    real = mode == 'real'
    # Context defaults also support older direct launch-construction callers.
    options = context.launch_configurations
    scene_option = options.get('simulation_scene', 'auto')
    stub_option = options.get('end_effector_stub', 'false')
    end_effector = options.get('end_effector', 'none')
    workcell_option = options.get('workcell', 'false')
    if scene_option not in ('auto', 'true', 'false') or stub_option not in ('true', 'false'):
        raise ValueError('Invalid simulation_scene/end_effector_stub option')
    if end_effector not in ('none', 'stub', 'gripper') or workcell_option not in ('true', 'false'):
        raise ValueError('end_effector must be none/stub/gripper; workcell true/false')
    if stub_option == 'true':
        end_effector = 'stub'  # Legacy spelling.
    # auto: reference table + safety boxes in fake mode only. Real mode may opt in
    # explicitly with simulation_scene:=true once the boxes match the real bench.
    simulation = not real if scene_option == 'auto' else scene_option == 'true'
    stub = end_effector == 'stub'
    workcell = workcell_option == 'true'
    if real and stub:
        raise ValueError('The orange end-effector stub is simulation-only; use end_effector:=gripper')
    if stub and not simulation:
        raise ValueError('end_effector_stub requires simulation_scene')
    tcp_link = value('tcp_link')
    if tcp_link == 'auto':
        tcp_link = 'tool0' if end_effector == 'none' else 'gripper_tcp'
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
                   'initial_joint_controller': controller,
                   # Real robot only: the driver sends its control program over the network
                   # (robot in Remote Control mode), so nothing is loaded or played on the
                   # pendant. Resend it after a stop: scripts/cablebot.sh robot-program.
                   'headless_mode': 'true' if (real and options.get('headless_mode', 'false') == 'true') else 'false',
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
    description = share('cablebot_description')
    scene_nodes = []
    required_objects = []
    scene_files = []
    if simulation:
        scene_files.append(os.path.join(description, 'config', 'simulation_scene.yaml'))
    workcell_file = options.get('workcell_config', '') or os.path.join(description, 'config', 'workcell.yaml')
    gripper_file = options.get('gripper_config', '') or os.path.join(description, 'config', 'gripper.yaml')
    # static_port_box false: the port box enters the planning scene only when the mission
    # detects it (update_scene), so RViz shows no box until the D435 sees one.
    if workcell and options.get('static_port_box', 'true') == 'true':
        scene_files.append(workcell_file)
    if simulation or workcell or end_effector != 'none':
        if simulation and not workcell and end_effector in ('none', 'stub'):
            # Unchanged legacy model files (also used directly by tests).
            filename = 'cablebot_sim_stub.urdf.xacro' if stub else 'cablebot_sim.urdf.xacro'
            description_file = os.path.join(description, 'urdf', filename)
        else:
            # ur_control.launch.py only forwards UR arguments to xacro, so bake the
            # Cablebot options into a wrapper whose arg defaults the include honours.
            settings = {'end_effector': end_effector, 'table_visual': str(simulation).lower(),
                        'workcell': str(workcell).lower(), 'show_cable': 'false', 'show_fixture': 'false',
                        'workcell_frames': options.get('static_port_box', 'true'),
                        'gripper_config': gripper_file, 'workcell_config': workcell_file}
            wrapper = ['<?xml version="1.0"?>',
                       '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="$(arg name)">']
            wrapper += ['  <xacro:arg name="%s" default="%s"/>' % item for item in settings.items()]
            wrapper += ['  <xacro:include filename="%s"/>' % os.path.join(description, 'urdf', 'cablebot.urdf.xacro'),
                        '</robot>', '']
            directory = tempfile.mkdtemp(prefix='cablebot_description_')
            description_file = os.path.join(directory, 'cablebot_generated.urdf.xacro')
            with open(description_file, 'w') as stream:
                stream.write('\n'.join(wrapper))
        # Absolute description file keeps upstream UR config/calibration ownership.
        driver_args['description_file'] = description_file
    if scene_files:
        configs = []
        for filename in scene_files:
            with open(filename) as stream:
                configs.append(yaml.safe_load(stream))
        required_objects = scene_object_ids(configs)
        scene_nodes = [Node(package='cablebot_bringup', executable='simulation_scene',
                            output='screen', parameters=[{'scene_files': scene_files}])]
    robot = {'robot_description': xacro.process_file(
        description_file, mappings=model_args).toxml()}
    semantic_xml = xacro.process_file(
        os.path.join(moveit, 'srdf', 'ur.srdf.xacro'), mappings={'name': 'ur'}).toxml()
    # tool0/flange are zero-geometry fixed frames: the physical mounting
    # neighbour of any tool is wrist_3_link. Exclude only touching pairs.
    pairs = {'stub': [('wrist_3_link', 'end_effector_stub_link')],
             'gripper': [('wrist_3_link', 'gripper_base_link'),
                         ('gripper_base_link', 'gripper_jaws_link'),
                         ('gripper_base_link', 'gripper_body_link'),
                         ('gripper_body_link', 'gripper_jaws_link')]}.get(end_effector, [])
    # A camera bolted to the tool cannot collide with the tool or the wrist.
    model_root = ET.fromstring(robot['robot_description'])
    camera_links = [l.attrib['name'] for l in model_root.findall('link')
                    if l.find('collision') is not None and l.attrib['name'].startswith('camera')]
    tool_links = {l.attrib['name'] for l in model_root.findall('link')} & {
        'wrist_3_link', 'gripper_base_link', 'gripper_body_link', 'gripper_jaws_link', 'end_effector_stub_link'}
    pairs = pairs + [(tool, cam) for cam in camera_links for tool in sorted(tool_links)]
    if pairs:
        semantic_root = ET.fromstring(semantic_xml)
        for link1, link2 in pairs:
            ET.SubElement(semantic_root, 'disable_collisions', link1=link1,
                          link2=link2, reason='Adjacent')
        semantic_xml = ET.tostring(semantic_root, encoding='unicode')
    semantic = {'robot_description_semantic': semantic_xml}
    kinematics = load('kinematics.yaml')
    # Humble UR releases ship either a parameter-file wrapper or a bare mapping.
    if '/**' in kinematics:
        kinematics = kinematics['/**']['ros__parameters']
    kinematics = kinematics.get('robot_description_kinematics', kinematics)
    # Upstream 5 ms lets KDL give up on the seeded attempt and restart from random
    # seeds, which returns far IK branches; allow it to converge from the seed.
    for solver in kinematics.values():
        if isinstance(solver, dict):
            solver['kinematics_solver_timeout'] = max(float(solver.get('kinematics_solver_timeout', 0)), 0.05)
    limits = load('joint_limits.yaml')
    # Pilz requires Cartesian limits even for PTP (joint-space) motions; LIN uses them.
    limits['cartesian_limits'] = {'max_trans_vel': 0.25, 'max_trans_acc': 0.5,
                                  'max_trans_dec': -0.5, 'max_rot_vel': 1.0}
    models = [robot, semantic, {'robot_description_kinematics': kinematics},
              {'robot_description_planning': limits}, {'use_sim_time': False}]
    pipeline = {'planning_plugin': 'ompl_interface/OMPLPlanner',
                'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                                    'default_planner_request_adapters/FixWorkspaceBounds '
                                    'default_planner_request_adapters/FixStartStateBounds '
                                    'default_planner_request_adapters/FixStartStateCollision '
                                    'default_planner_request_adapters/FixStartStatePathConstraints',
                'start_state_max_bounds_error': 0.1}
    pipeline.update(load('ompl_planning.yaml'))
    # Denser edge collision checks: the tool passes close to the safety boxes, and
    # the default resolution lets post-smoothing paths clip them.
    group = pipeline.setdefault('ur_manipulator', {})
    group['longest_valid_segment_fraction'] = 0.002
    group['default_planner_config'] = 'RRTConnectkConfigDefault'  # RViz panel default too
    # OMPL stays the default pipeline (RViz panel, fallback). Pilz PTP, when installed,
    # gives the motion endpoint UR movej-like straight joint-space moves; move_group
    # re-checks every computed path against the planning scene before returning it.
    planning = {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': pipeline}
    try:
        share('pilz_industrial_motion_planner')
        planning['planning_pipelines'].append('pilz_industrial_motion_planner')
        planning['pilz_industrial_motion_planner'] = {
            'planning_plugin': 'pilz_industrial_motion_planner/CommandPlanner',
            'request_adapters': '', 'default_planner_config': 'PTP'}
    except Exception:  # PackageNotFoundError: motion endpoint falls back to OMPL.
        pass
    controllers = load('controllers.yaml')
    controllers['scaled_joint_trajectory_controller']['default'] = real
    controllers['joint_trajectory_controller']['default'] = not real
    config = [value('pickup_config')] if value('pickup_config') else []
    speed = {}
    scale = options.get('velocity_scale', '')
    if scale:
        if not 0 < float(scale) <= (1.0 if not real else 0.3):
            raise ValueError('velocity_scale must be in (0, 1] (real robot: at most 0.3)')
        speed = {'velocity_scale': float(scale), 'acceleration_scale': float(scale)}
    if not real:
        # Fake mode only: allow the held-connector box so RViz shows the payload.
        speed['payload_geometry_configured'] = True
    overrides = []
    if speed:
        # Node-specific entries in pickup_config beat wildcard dict/-p parameters,
        # so write the overrides as a LATER node-specific parameter file.
        handle, override_file = tempfile.mkstemp(prefix='cablebot_motion_', suffix='.yaml')
        with os.fdopen(handle, 'w') as stream:
            yaml.safe_dump({'motion_controller': {'ros__parameters': speed}}, stream)
        overrides = [override_file]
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
                 # Real UR: the pendant speed slider (scaled JTC) stretches execution
                 # time, so MoveIt's duration check would cancel valid moves ("taking too
                 # long"). Upstream ur_moveit_config disables it for the same reason.
                 'trajectory_execution.execution_duration_monitoring': not real,
             }]),
        Node(package='cablebot_motion', executable='motion_controller', output='screen',
             parameters=models + config + overrides + [{
                 'tcp_link': tcp_link,
                 'execution_enabled': value('execute').lower() == 'true',
                 'scene_ready': value('scene_ready').lower() == 'true',
                 **({'required_scene_objects': required_objects} if required_objects else {}),
             }]),
        Node(package='rviz2', executable='rviz2', name='rviz2_moveit', output='screen',
             condition=IfCondition(LaunchConfiguration('launch_rviz')),
             # CABLEBOT_RVIZ_CONFIG: another config file, e.g. the dashboard's lighter one
             # (set by launch_manager for sessions shown in the browser). Unset = the default.
             arguments=['-d', os.environ.get('CABLEBOT_RVIZ_CONFIG') if os.path.isfile(
                 os.environ.get('CABLEBOT_RVIZ_CONFIG', '')) else os.path.join(
                     share('cablebot_bringup'), 'config', 'cablebot_sim.rviz')],
             parameters=models + [planning]),
        # Perception topics -> RViz markers (cable/port/grasp/waypoints).
        Node(package='cablebot_bringup', executable='pose_markers', output='screen'),
    ] + ([
        # The two gripper fingers as mesh markers that open and close with the gripper (RViz only).
        Node(package='cablebot_bringup', executable='gripper_visual', output='screen',
             parameters=[{'gripper_config': gripper_file}]),
    ] if end_effector == 'gripper' else []) + scene_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_mode', default_value='fake', choices=['fake', 'real']),
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('robot_calibration', default_value=''),
        DeclareLaunchArgument('pickup_config', default_value=''),
        DeclareLaunchArgument('tcp_link', default_value='auto',
                              description='auto = gripper_tcp with a tool, tool0 without'),
        DeclareLaunchArgument('execute', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('scene_ready', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('simulation_scene', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('end_effector_stub', default_value='false', choices=['true', 'false'],
                              description='Legacy: same as end_effector:=stub'),
        DeclareLaunchArgument('end_effector', default_value='gripper', choices=['none', 'stub', 'gripper']),
        DeclareLaunchArgument('static_port_box', default_value='true', choices=['true', 'false'],
                              description='false: no fixed port box object or box/port/cable frames; the detected ones only'),
        DeclareLaunchArgument('workcell', default_value='true', choices=['true', 'false'],
                              description='PC/backplate collision objects + port/cable TF frames'),
        DeclareLaunchArgument('headless_mode', default_value='false', choices=['true', 'false'],
                              description='Real robot: driver sends the program itself (Remote Control mode)'),
        DeclareLaunchArgument('velocity_scale', default_value='',
                              description='Override motion velocity/acceleration scaling (empty = config)'),
        DeclareLaunchArgument('gripper_config', default_value='',
                              description='Empty = cablebot_description/config/gripper.yaml'),
        DeclareLaunchArgument('workcell_config', default_value='',
                              description='Empty = cablebot_description/config/workcell.yaml'),
        OpaqueFunction(function=start),
    ])
