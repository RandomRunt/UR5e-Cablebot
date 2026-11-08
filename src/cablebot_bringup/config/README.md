Deployment configuration to add after measurement:
- fixture registration and camera extrinsics (no placeholder identity transforms)
- connector profiles: grasp offsets, insertion depth, force/travel/time limits
- waypoint policy: clearance heights, standoff and orientations
- port metadata: URDF frame, connector type and occupancy policy
- real driver joint/wrench topic remaps and controller action names


Package layout: perception nodes live in `cablebot_perception`; mission, motion and gripper live in their `cablebot_*` packages. ROS node names and parameter sections are unchanged. Deployment MoveIt overrides and measured calibration profiles belong here (machine-specific values in ignored `config/local/`). Robot/table/tool files now live in `cablebot_description`; measured deployment geometry still needs to replace the optional placeholder tool. Simulation scene dimensions live in its `config/simulation_scene.yaml`, separate from real calibration. `simulation_scene: auto` enables reference obstacles only for fake hardware; `end_effector_stub` defaults false.

Gripper high-level command service defaults disabled (`gripper_controller.command_enabled: false`). FSR raw ADC/voltage telemetry is read continuously in serial mode. Firmware owns OPEN/CLOSE/HOME angle bounds and optional calibrated sustained-contact detection; see `firmware/teensy_gripper/README.md`. High-level completion does not supply measured-width/grip results to the mission.
