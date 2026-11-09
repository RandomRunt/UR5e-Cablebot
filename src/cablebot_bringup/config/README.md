Deployment configuration to add after measurement:
- fixture registration and camera extrinsics (no placeholder identity transforms)
- connector profiles: grasp offsets, insertion depth, force/travel/time limits
- clearance heights and standoffs
- port metadata: URDF frame, connector type and occupancy policy
- real driver joint/wrench topic remaps and controller action names


Package layout: perception nodes live in `cablebot_perception`; mission, motion and gripper live in their `cablebot_*` packages. ROS node names and parameter sections are unchanged. Deployment MoveIt overrides and measured calibration profiles belong here (machine-specific values in ignored `config/local/`). Robot/table/tool files now live in `cablebot_description`; measured deployment geometry still needs to replace the optional placeholder tool. Simulation scene dimensions live in its `config/simulation_scene.yaml`, separate from real calibration. `simulation_scene: auto` enables reference obstacles only for fake hardware; `end_effector_stub` defaults false.

Gripper high-level commands default disabled (`gripper_controller.command_enabled: false`). The serial host selects FSR mode (`use_fsr: true`) without arming; inspect telemetry and explicitly REARM. Configure measured safe `open_angle_deg` / `close_angle_deg` and calibrate the firmware threshold before enabling `require_force_contact: true` CLOSE. The shared YAML requires contact by default when commands are enabled. For the mission select `gripper_interface: control`; CLOSE must return both contact flags before payload attachment and fresh valid FSR telemetry is required while carrying. Default action mode remains available for mocks/measured-width backends. Remove old INA219 parameters and rebuild interfaces/consumers. See `docs/PICKUP_TESTING.md` section 5 and `firmware/teensy_gripper/README.md`. FSR contact is not measured width or verified cable retention.
