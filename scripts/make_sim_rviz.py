#!/usr/bin/env python3
"""Create cablebot_sim.rviz without RViz's file dialog.

Copies the installed UR MoveIt RViz config and adds two Image displays
(webcam and D435). Usage:
    python3 scripts/make_sim_rviz.py [OUTPUT_PATH]
Default output: ~/cablebot_sim.rviz
"""
import os
import sys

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
    out = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/cablebot_sim.rviz')
    src = os.path.join(get_package_share_directory('ur_moveit_config'), 'config', 'moveit.rviz')
    with open(src) as f:
        cfg = yaml.safe_load(f)
    displays = cfg['Visualization Manager']['Displays']
    existing = {d.get('Name') for d in displays}
    for name, topic in IMAGES:
        if name not in existing:
            displays.append(image_display(name, topic))
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, default_flow_style=False, sort_keys=False)
    print(f'Wrote {out} (based on {src})')


if __name__ == '__main__':
    main()
