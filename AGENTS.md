# Cablebot repository guidance and progress

Last reviewed: 2026-10-20. This file applies to the whole repository.

## Working agreement

- Target **Ubuntu 22.04 LTS and ROS 2 Humble only**. Use system Python 3.10 and Humble APIs, package names and launch arguments.
- Read this file and `docs/PICKUP_TESTING.md` before implementation. Inspect the relevant source before relying on a status entry here.
- Preserve existing user changes. Keep generated `build/`, `install/` and `log/` output out of source changes.
- Keep mock operation explicit. Do not represent synthetic observations, placeholder transforms, or successful mock tests as physical hardware validation.
- Preserve plan-only defaults and existing execution, calibration, collision-scene and stop checks when changing motion code.
- After meaningful implementation work, update the status table and append a dated progress entry here. Record what changed, checks actually run, their outcomes, and remaining limitations. Do not mark work verified merely because code or a test exists.
- Keep usage instructions in `docs/PICKUP_TESTING.md` aligned with changed commands. The README contains broader design proposals; those are not all implemented.

## Current implemented scope

The current mission picks up one labelled connector from a stationary table and
carries it to a fixture staging waypoint. Its eight steps, defined in
`src/mission_pkg/mission_pkg/sequence.py`, are:

`observe_workspace -> move_cable -> observe_depth -> open_gripper -> approach -> close_gripper -> lift -> move_fixture`

Completion means the cable is held at fixture staging. Insertion, release,
return home and repeated cable handling are not implemented in this sequence.

## Implementation status

| Area | Source | Current state |
| --- | --- | --- |
| Mission sequencing | `src/mission_pkg/` | Eight-stage pickup/transfer sequence, manual stepping and task action; failed stages require reset. Physical operation remains unverified. |
| Observation recording | `capture.launch.py`, `scripts/record_session.sh` | Camera/perception/mission capture with configured fake/real robot mode, execution disabled and SQLite rosbag topic selection. Synthetic status/static-TF bag check and short physical LifeCam/D435 colour/aligned-depth recording passed; sustained acquisition and calibrated perception remain unverified. |
| Mock backend | `src/cablebot_bringup/` | Synthetic observations and motion endpoints for isolated mission debugging. |
| Webcam | `src/webcam_pkg/`, `src/port_perception_pkg/` | V4L2 driver launch plus standalone OpenCV publisher, marker localisation, optional black-object segmentation in separate ROIs and calibrated table-plane projection; detector accepts sensor-data QoS. Live V4L2 capture remains unverified. |
| RGB-D pickup perception | `src/cable_perception_pkg/` | Marker-based USB-A/RJ45 classification and depth deprojection; optional black-object depth observation reports unknown type and is rejected by the mission. Visual port detection remains unimplemented. |
| Camera calibration | `scripts/calibrate_webcam.py` | Interactive four-point table calibration helper. Measured deployment calibration still required. |
| MoveIt motion | `src/manipulation_pkg/src/motion_controller.cpp` | Independent motion endpoint, planning/execution controls, stop/rearm and held-object geometry support. Real paths and scene require validation. |
| Full manipulation action | `src/manipulation_pkg/src/manipulation_controller.cpp`, `include/manipulation_pkg/task_modules.hpp` | Architecture scaffold with unfinished task modules; separate from the implemented motion endpoint. |
| Gripper host | `src/gripper_control_pkg/` | Mock and Teensy serial modes; pseudo-terminal test exists for host protocol behaviour. |
| Teensy firmware | `firmware/teensy_gripper/teensy_gripper.ino` | Protocol skeleton; motor control, measured feedback and MCU motion/timeout handling remain incomplete. |
| UR5e simulation | `src/cablebot_bringup/launch/pickup.launch.py`, `robot_sim.launch.py`, `scripts/setupSimWithCameras.sh` | Modular mission/camera/perception/gripper bringup with fake-default UR5e and explicit real mode requiring IP/calibration, shared MoveIt models and camera-enabled RViz. Real-mode launch construction passed; physical connection remains unverified. Headless MoveIt planning and default execution rejection passed; RViz launch-argument isolation checked. Camera capture, GUI rendering and trajectory execution remain unverified. |
| Robot/deployment configuration | `src/cablebot_description/`, `src/cablebot_moveit_config/`, `src/cablebot_bringup/config/` | Central `config/bringup.yaml` for devices, launch options and node parameters; deployment scaffolds/examples. Measured TCP, camera/fixture registration, collision geometry and controller configuration still required. |
| Other architecture packages | `src/ui_pkg/`, `src/static_frames_pkg/`, `src/depth_camera_pkg/` | Stubs/adapters; not complete UI, calibrated TF deployment or a replacement RealSense driver. |
| Seating verification | `src/verification_pkg/` | Stub reports verification unimplemented; no validated seating detection. |

## Build and validation

Build from a clean Humble terminal, from the repository root:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
```

Use checks appropriate to the changed component:

```bash
# Algorithm/state tests; requires OpenCV and NumPy.
/usr/bin/python3 tests/test_pickup_units.py
# ROS mock integration; starts mock nodes in DDS domain 87.
/usr/bin/python3 tests/test_mock_mission.py
# Serial host integration; pseudo-terminal in DDS domain 88, no Teensy.
/usr/bin/python3 tests/test_gripper_serial.py
# Shell script syntax and patch whitespace.
bash -n scripts/*.sh
git diff --check
```

Run the ROS integration tests separately because they configure their own domains.
These tests do not establish calibration accuracy, collision-free physical motion,
camera availability or working Teensy motor firmware. Record hardware testing separately.

## Outstanding work

- Complete and validate Teensy motor control and sensor feedback.
- Measure camera extrinsics, table calibration, fixture registration and gripper TCP; validate pickup orientation.
- Provide deployment robot/fixture geometry and validate collision scenes and controller selection.
- Exercise Humble fake-hardware simulation, MoveIt trajectory execution and both real camera streams end to end.
- Validate real pickup and transfer incrementally using the testing guide.
- Implement insertion/contact monitoring and seating verification before extending mission completion beyond staging.
- Finish the full manipulation action and remaining architecture stubs as required by the actual deployment scope.

## Progress log

### 2026-10-20 — Humble-only simulation and scripts

- Added Ubuntu 22.04/Humble checks to the shared shell environment and removed newer-distro simulation branches.
- Used `use_fake_hardware:=true`, added package checks, and passed terminal command arguments separately to support paths with spaces.
- Fixed RViz generation to use Humble's `ur_moveit_config/rviz/view_robot.rviz`; regenerated the checked-in config with Best Effort camera subscriptions and included `.rviz` files in bringup package installation.
- Updated `docs/PICKUP_TESTING.md` with simulation instructions.
- Passed shell/Python syntax checks, RViz YAML/generation checks, rejection of a sourced non-Humble distro, mocked four-terminal launch checks, and `git diff --check`.
- Full simulation was not run: a required ROS package was missing in the local environment. Terminal launch validation mocked package checks and terminal creation. No GUI, camera, robot or firmware validation was performed.

### 2026-10-20 — Repository progress tracking

- Created this file after reviewing repository documentation, package sources, mission stages, firmware TODOs and existing tests.
- Recorded implemented components separately from scaffolds and physical validation still needed. Existing test suites were inspected, not rerun for this documentation change.
- Future entries should state concrete changes and verification evidence, and update the table above when status changes.

### 2026-10-20 — RViz / mission integration review

- Passed all six pickup unit tests and the ROS mock mission integration test (manual stages, action run and failure/cancellation cases). The ROS test was rerun outside the sandbox to avoid DDS socket restrictions.
- Confirmed `setupSimWithCameras.sh` starts only UR driver, MoveIt/RViz and camera drivers. It does not start the mission, Cablebot motion endpoint, waypoint/depth perception or gripper controller.
- Confirmed the mock backend accepts motion requests without MoveIt planning, trajectory execution or joint-state updates. A successful mock mission therefore does not animate the UR robot in RViz.
- The installed Humble MoveIt config defaults to `scaled_joint_trajectory_controller`, while the simulation script selects `joint_trajectory_controller` in the driver. Controller selection must be aligned before execution validation. Do not enable simulation time as a workaround without a clock publisher.
- Full mission integration also needs matching URDF/SRDF/kinematics, a configured TCP, payload geometry and execution/scene assertions; preserve existing motion checks.
- `realsense2_camera` is missing locally. An isolated offscreen RViz smoke test failed while creating its GLX rendering window (`Invalid parentWindowHandle`); this does not establish a config/plugin failure. Visual rendering and mission-driven robot motion remain unverified.

### 2026-10-20 — Integrated mission / camera / RViz bringup

- Added `pickup.launch.py` including separate fake robot/MoveIt/RViz, V4L2 webcam, librealsense-backed D435, perception, gripper and mission child launches. The mission starts without mock observations or automatic goals; individual groups can be disabled.
- Shared expanded UR model, SRDF, kinematics and joint limits across MoveIt, motion endpoint and RViz. Fixed the SRDF group naming and handled the installed Humble kinematics parameter-file wrapper. Selected `joint_trajectory_controller` explicitly without enabling simulation time.
- Kept execution, scene, orientation and payload checks; gripper defaults disabled. The built-in robot is an upstream empty-arm fake UR5e with `tool0`, not a calibrated gripper deployment. No camera extrinsics or collision geometry are invented.
- Added optional shared pickup parameter YAML and camera/device options; switched the webcam detector subscription to sensor-data QoS to accept V4L2 best-effort streams as well as reliable publishers. Updated simulation shortcut, CLI and testing guide.
- Built `cablebot_bringup` successfully; Humble launch construction and parameter evaluation passed for all new child launches (D435 wrapper constructed, upstream package unavailable). Six pickup unit tests and the existing ROS mock mission regression passed (the latter outside the sandbox for DDS). Shell syntax and whitespace checks passed.
- Outside the sandbox (required for DDS sockets), headless fake-driver/MoveIt/mission startup passed after correcting two issues found in the first smoke run. A `/motion/move` plan returned `success=True`, `Plan valid; not executed`; an execution request was rejected by the default gate. Fake joint trajectory controller activated. The probe stopped its launch afterwards; upstream/ROS shutdown emitted interrupt traces. No trajectory execution, GUI rendering, live USB acquisition, full camera-driven mission or physical hardware was validated. `realsense2_camera` remains missing locally; no octomap sensor plugin is configured.

### 2026-10-20 — Central bringup configuration

- Added `src/cablebot_bringup/config/bringup.yaml` with devices, serial numbers, launch switches, execution/calibration gates and per-node motion, mission, perception and gripper settings. Parent launch loads it by default; `bringup_config:=...` selects a machine-local copy and command-line launch arguments take precedence.
- Relative calibration/parameter-file paths in YAML resolve from its directory. Unknown bringup keys fail explicitly. Gripper now accepts the shared node-parameter YAML; simulation shortcut no longer overrides the configured webcam unless `WEBCAM_DEV` is supplied.
- Updated the testing guide with the copy/edit/run workflow. Three Humble configuration tests passed, covering defaults, CLI precedence, relative paths, serial-string preservation, ROS parameter-file parsing and typo rejection. `cablebot_bringup` rebuilt successfully with the new YAML installed. Shell syntax and `git diff --check` passed. No ROS nodes, camera streams, GUI or robot motion were run for this configuration change.

### 2026-10-20 — Stationary observation capture and rosbag workflow

- Added `capture.launch.py` and `scripts/cablebot.sh capture`: existing cameras, perception, mission and fake-arm/RViz bringup with execution/scene gates forced false and gripper disabled. No goal is submitted. It does not control other externally launched motion servers.
- Added `scripts/record_session.sh` / `cablebot.sh record` for real camera RGB, aligned depth/intrinsics, annotated images, marker pixels, connector detections, calibrated waypoints when available, mission status, TF and ROS logs. SQLite output defaults to ignored timestamped `recordings/`; existing output directories are rejected. Added transient-local static-TF recording QoS and rosbag dependencies.
- Documented stationary marker trials, topic-rate/message-count checks, calibration limitations, raw-image disk usage, stop/finalise order and playback without duplicate live publishers. Bags store topic messages, not service call results, parameter files or RViz screenshots.
- Build of `cablebot_bringup`, three existing configuration tests, capture-gate construction checks, shell syntax and whitespace checks passed. Outside the sandbox in isolated DDS domain 92, the actual recorder produced and finalised a temporary SQLite bag containing 127 synthetic status messages and one static TF published before recorder startup; temporary test data was removed. This proves recorder/QoS wiring only, not camera capture.
- Previous installation inspection confirmed V4L2 0.6.2, librealsense 2.58.4 and RealSense ROS wrapper 4.58.4 with resolved libraries. Three built-in webcam frames were captured via `v4l2-ctl`; the D435 was absent from USB enumeration then. Live ROS camera streaming, RViz rendering and a complete dual-camera bag remain unverified. No physical robot operation was tested.

### 2026-10-20 — RViz launch argument isolation

- Investigated the reported bringup log: no RViz process was started. The upstream UR include set `launch_rviz=false` in the shared launch context, disabling Cablebot RViz too.
- Scoped the UR driver include so its arguments cannot overwrite the surrounding launch settings.
- Passed a Humble launch-context check for both `launch_rviz=true` and `false`, verifying the upstream value remains false inside the group and the Cablebot value is restored afterwards. Rebuilt `cablebot_bringup` successfully; whitespace check passed.
- No GUI rendering or hardware validation performed. The reported MoveIt shutdown crash is separate and remains unresolved.

### 2026-10-20 — Explicit real UR5e bringup option

- Added `robot_mode:=real`, `robot_ip` and `robot_calibration` to integrated pickup/central YAML. Fake remains the default; capture explicitly forces fake mode. Real mode requires an IP and existing calibration file and loads the same extracted kinematics into the driver and planning/display models.
- Real mode selects the scaled trajectory controller. Default plan-only operation keeps that controller inactive and disables MoveIt trajectory execution, including RViz execution. Explicit real execution also requires scene readiness; existing motion/mission gates remain. Headless control is disabled and no goal is submitted.
- Updated testing instructions with calibration extraction, real launch, state/controller checks and empty-arm model limitations.
- Passed three real/fake launch-construction tests (using the upstream example kinematics strictly as a test fixture), three existing central configuration tests, bringup package build, shell syntax and whitespace checks. No ROS nodes, network connection, real state acquisition, GUI or physical motion were tested. Actual robot IP/calibration and measured deployment model remain required.

### 2026-10-20 — Real hardware state in capture mode

- At user request, capture now respects configured/CLI robot mode instead of forcing fake hardware. Default central configuration remains fake; local real configuration requires the existing robot IP/calibration checks.
- Preserved forced execution/scene gates off and gripper disabled. Real capture keeps the trajectory controller inactive and MoveIt execution disabled; no goal is submitted. Updated capture instructions to distinguish real state from synthetic TF.
- Four launch-construction tests passed, including capture gate preservation. Bringup rebuilt successfully and whitespace check passed. No physical connection or motion validated; calibration extraction previously failed and the required local calibration file remains absent.

### 2026-10-20 — Course-reference nominal UR5e kinematics

- Located the supplied real-robot reference at `~/4231SuppliedCode-main/4231_scripts/setupRealur5e.sh` (the requested directory name was absent). It uses robot IP 192.168.0.100 and omits a calibration override, selecting the installed UR driver's default kinematics.
- At user request, created ignored local `config/local/ur5e_calibration.yaml` from those exact installed UR5e nominal values, with comments explicitly distinguishing them from robot-extracted factory calibration. The existing local capture config selects this file with execution disabled.
- YAML content equality against the upstream source passed. Launch construction using the local config passed; whitespace check passed. No real driver connection, calibration match, TCP accuracy or hardware motion validated. Replace nominal values with extracted calibration before accurate positioning/pickup.

### 2026-10-20 — Require and verify camera frames in rosbag recording

- Inspected `recordings/trial_01`: only five rosout messages, no camera topics. No camera publishers were visible during initial diagnosis.
- Added `scripts/check_camera_streams.py` preflight: require nonempty LifeCam, D435 colour and aligned-depth images within 15 seconds before creating a bag; report missing streams and abort otherwise. Added explicit best-effort/volatile camera recording QoS and aligned documentation.
- With real cameras in isolated DDS domain 94, started camera-only bringup (robot, mission, gripper and perception disabled), ran the actual recording shortcut and finalised a temporary bag. Verified 154 LifeCam, 253 D435 colour and 222 aligned-depth image messages in `/tmp/cablebot-camera-validation-1792472561`. Stopped the test camera launch afterwards. This establishes short live camera acquisition and recording, not calibration accuracy or robot validation.
- Missing-stream check in empty DDS domain 95 rejected recording as intended. Python compilation, shell syntax and whitespace checks passed. The existing trial bag remains unchanged; missing footage cannot be recovered from it.

### 2026-10-20 — Black cable / fixture observation mode

- Added opt-in `detection_mode: black` with HSV value threshold and normalized ROIs. Webcam distinguishes cable/fixture by separate configured regions and rejects overlapping regions, clipped objects and multiple qualifying components. Shared dark segmentation lives in cable_perception_pkg; port_perception_pkg declares the runtime dependency. Existing coloured-label mode remains the package default.
- D435 black mode deprojects one dark foreground component only with valid centroid depth, reports unknown connector type, unresolved orientation and heuristic confidence. Existing mission type checks reject it; this is not validated connector recognition or safe grasp estimation.
- User confirmed light table/separate areas. Enabled black mode in ignored local bringup config with provisional cable-left/fixture-right webcam regions and full D435 cable ROI; actual image layout and threshold still need checking. Added tuning/limitations and debug topic instructions to testing guide.
- Eight algorithm tests passed, including dark region separation, unknown typing/deprojection, ambiguity, clipping, missing ROI and invalid depth. Both perception packages rebuilt successfully; whitespace check passed. No live black-object trial, calibration accuracy or physical pickup validated.
