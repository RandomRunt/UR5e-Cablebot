Deployment configuration to add after measurement:
- fixture registration and camera extrinsics (no placeholder identity transforms)
- connector profiles: grasp offsets, insertion depth, force/travel/time limits
- waypoint policy: clearance heights, standoff and orientations
- port metadata: URDF frame, connector type and occupancy policy
- real driver joint/wrench topic remaps and controller action names


Package layout: perception nodes live in `cablebot_perception`; mission, motion and gripper live in their `cablebot_*` packages. ROS node names and parameter sections are unchanged. Deployment MoveIt overrides and measured calibration profiles belong here (machine-specific values in ignored `config/local/`). Robot/tool URDF and meshes should go in a populated description package when available; the old empty description/MoveIt packages were removed.
