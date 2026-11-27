#!/usr/bin/env python3
"""Create cablebot_sim.rviz without RViz's file dialog.

Copies the ROS 2 Humble UR MoveIt RViz config, enables world/scene geometry,
and adds the Cablebot displays: Cablebot TF frames (tool, TCP, cable, ports, PC,
cameras), perception markers, representative-path targets, the current motion
target and three D435 Image displays (colour, depth, detections). Usage:
    python3 scripts/make_sim_rviz.py [OUTPUT_PATH]
    python3 scripts/make_sim_rviz.py --update [PATH]   # re-apply to an existing file
Default output: src/cablebot_bringup/config/cablebot_sim.rviz
"""
import os
import sys
from pathlib import Path

import yaml

IMAGES = [
    ('D435', '/camera/camera/color/image_raw'),
    ('D435 depth', '/camera/camera/aligned_depth_to_color/image_raw'),
    ('D435 detections', '/depth/debug_image'),
    ('YOLO detections', '/yolo/debug_image'),
]


def image_display(name, topic):
    return {
        'Class': 'rviz_default_plugins/Image',
        'Enabled': True,
        'Name': name,
        'Max Value': 1,
        'Median window': 5,
        'Min Value': 0,
        'Normalize Range': True,
        'Value': True,
        'Topic': {
            'Value': topic,
            'Depth': 5,
            'Durability Policy': 'Volatile',
            'History Policy': 'Keep Last',
            'Reliability Policy': 'Best Effort',
        },
    }


# Only frames that move with the robot: the workcell's fixed cable/port placeholder frames
# would look like detections that never update. Live detections are the markers.
TF_FRAMES = ['world', 'base_link', 'tool0', 'gripper_base_link', 'gripper_tcp',
             'camera_link', 'camera_color_optical_frame', 'detected_cable', 'detected_port_box',
             'detected_port_usb_a', 'detected_port_rj45']


def topic(value, reliability='Reliable'):
    return {'Depth': 5, 'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
            'Reliability Policy': reliability, 'Value': value}


def cablebot_displays():
    frames = {'All Enabled': False}
    frames.update({name: {'Value': True} for name in TF_FRAMES})
    return [
        {'Class': 'rviz_default_plugins/TF', 'Enabled': True, 'Name': 'Cablebot frames',
         'Frame Timeout': 2, 'Frames': frames, 'Marker Scale': 0.25, 'Show Arrows': False,
         'Show Axes': True, 'Show Names': True, 'Update Interval': 0, 'Value': True},
        {'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
         'Name': 'Cable/port detections', 'Namespaces': {}, 'Topic': topic('/cablebot/markers'),
         'Value': True},
        {'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
         'Name': 'Gripper fingers', 'Namespaces': {}, 'Topic': topic('/cablebot/gripper'),
         'Value': True},
        {'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
         'Name': 'Representative path targets', 'Namespaces': {},
         'Topic': topic('/representative_path/targets'), 'Value': True},
        {'Class': 'rviz_default_plugins/Pose', 'Enabled': True, 'Name': 'Motion target',
         'Shape': 'Axes', 'Axes Length': 0.08, 'Axes Radius': 0.005,
         'Topic': topic('/motion/target_pose'), 'Value': True},
    ]


def customise(cfg):
    manager = cfg['Visualization Manager']
    manager.setdefault('Global Options', {})['Fixed Frame'] = 'world'
    displays = manager['Displays']
    for display in displays:
        if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning':
            # Table, safety boxes, PC and backplate are real MoveIt scene objects.
            scene = display.setdefault('Scene Geometry', {})
            scene['Show Scene Geometry'] = True
            # Faint collision boxes so the URDF table/PC/gripper visuals stay readable.
            scene['Scene Alpha'] = 0.3
            path = display.setdefault('Planned Path', {})
            path['Trajectory Topic'] = '/display_planned_path'
            path['Loop Animation'] = False
            path['Show Trail'] = False
            request = display.setdefault('Planning Request', {})
            request['Planning Group'] = 'ur_manipulator'
            request['Interactive Marker Size'] = 0.15
            # Show the LIVE robot only; tick "Query Goal State" in RViz to drag goals.
            request['Query Goal State'] = False
    view = manager.setdefault('Views', {}).setdefault('Current', {})
    if view.get('Class', 'rviz_default_plugins/Orbit') == 'rviz_default_plugins/Orbit':
        # Frame the arm, gripper, cable and PC rather than the whole lab.
        view.update({'Class': 'rviz_default_plugins/Orbit', 'Distance': 1.7,
                     'Focal Point': {'X': 0.3, 'Y': 0.15, 'Z': 0.2}, 'Pitch': 0.7, 'Yaw': 1.9})
    existing = {d.get('Name') for d in displays}
    for display in cablebot_displays():
        if display['Name'] not in existing:
            # Keep image panels last.
            index = next((i for i, d in enumerate(displays)
                          if d.get('Class') == 'rviz_default_plugins/Image'), len(displays))
            displays.insert(index, display)
    for name, image_topic in IMAGES:
        if name not in existing:
            displays.append(image_display(name, image_topic))
    return cfg


def dashboard(cfg):
    """Lighter variant for the browser dashboard (software-rendered on a small virtual display):
    no Image displays (the page shows the cameras itself), 10 fps, window sized for 1280x720,
    side panels collapsed."""
    displays = cfg['Visualization Manager']['Displays']
    displays[:] = [d for d in displays if d.get('Class') != 'rviz_default_plugins/Image']
    cfg['Visualization Manager']['Global Options']['Frame Rate'] = 10
    window = cfg['Window Geometry']
    # Side panels collapsed: on the small screen they would cover a third of the 3D view.
    window.update({'Width': 1280, 'Height': 690, 'X': 0, 'Y': 30,
                   'Hide Left Dock': True, 'Hide Right Dock': True})
    return cfg


def main():
    default = Path(__file__).resolve().parents[1] / 'src/cablebot_bringup/config/cablebot_sim.rviz'
    if len(sys.argv) > 1 and sys.argv[1] == '--dashboard':
        # From the generated default config: scripts/make_sim_rviz.py --dashboard [OUTPUT_PATH]
        out = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2
                                 else str(default.with_name('cablebot_dashboard.rviz')))
        with open(default) as f:
            cfg = dashboard(yaml.safe_load(f))
        with open(out, 'w') as f:
            yaml.safe_dump(cfg, f, default_flow_style=False, sort_keys=False)
        print(f'Wrote {out} (dashboard variant of {default})')
        return
    if len(sys.argv) > 1 and sys.argv[1] == '--update':
        out = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else str(default))
        with open(out) as f:
            cfg = customise(yaml.safe_load(f))
        with open(out, 'w') as f:
            yaml.safe_dump(cfg, f, default_flow_style=False, sort_keys=False)
        print(f'Updated {out}')
        return
    original_main(default)


def original_main(default):
    if os.environ.get('ROS_DISTRO') != 'humble':
        raise SystemExit('Source scripts/env.sh first (ROS 2 Humble on Ubuntu 22.04 LTS).')
    out = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else str(default))
    from ament_index_python.packages import get_package_share_directory
    src = os.path.join(get_package_share_directory('ur_moveit_config'), 'rviz', 'view_robot.rviz')
    with open(src) as f:
        cfg = yaml.safe_load(f)
    customise(cfg)
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, default_flow_style=False, sort_keys=False)
    print(f'Wrote {out} (based on {src})')


if __name__ == '__main__':
    main()
