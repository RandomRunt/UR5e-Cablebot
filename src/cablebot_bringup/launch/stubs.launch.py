"""Historical interface launch. Does not open cameras, robot or serial hardware."""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='depth_camera_pkg', executable='depth_camera', output='screen'),
        Node(package='port_perception_pkg', executable='port_locator', output='screen'),
        Node(package='cable_perception_pkg', executable='cable_pose_estimator', output='screen'),
        Node(package='static_frames_pkg', executable='static_frames', output='screen'),
        Node(package='ui_pkg', executable='task_ui', output='screen'),
        Node(package='mission_pkg', executable='mission_controller', output='screen'),
        Node(package='manipulation_pkg', executable='manipulation_controller', output='screen'),
        Node(package='verification_pkg', executable='connection_verifier', output='screen'),
        Node(package='gripper_control_pkg', executable='gripper_controller', output='screen'),
    ])
