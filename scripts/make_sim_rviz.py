#!/usr/bin/env python3
"""Create cablebot_sim.rviz without RViz's file dialog.

Copies the ROS 2 Humble UR MoveIt RViz config, enables world/scene geometry,
and adds two Image displays
(webcam and D435). Usage:
    python3 scripts/make_sim_rviz.py [OUTPUT_PATH]
Default output: src/cablebot_bringup/config/cablebot_sim.rviz
"""
import os
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

IMAGES = [
    ('Webcam', '/webcam/image_raw'),
    ('D435', '/camera/camera/color/image_raw'),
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


def main():
    if os.environ.get('ROS_DISTRO') != 'humble':
        raise SystemExit('Source scripts/env.sh first (ROS 2 Humble on Ubuntu 22.04 LTS).')
    default = Path(__file__).resolve().parents[1] / 'src/cablebot_bringup/config/cablebot_sim.rviz'
    out = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else str(default))
    src = os.path.join(get_package_share_directory('ur_moveit_config'), 'rviz', 'view_robot.rviz')
    with open(src) as f:
        cfg = yaml.safe_load(f)
    manager = cfg['Visualization Manager']
    manager.setdefault('Global Options', {})['Fixed Frame'] = 'world'
    displays = manager['Displays']
    # The table and safety boxes are real MoveIt scene objects, not image markers.
    for display in displays:
        if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning':
            display.setdefault('Scene Geometry', {})['Show Scene Geometry'] = True
    existing = {d.get('Name') for d in displays}
    for name, topic in IMAGES:
        if name not in existing:
            displays.append(image_display(name, topic))
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, default_flow_style=False, sort_keys=False)
    print(f'Wrote {out} (based on {src})')


if __name__ == '__main__':
    main()
