# Cablebot repository guidance and progress

Last reviewed: 2026-11-10. This file applies to the whole repository.

## Working agreement

- Target **Ubuntu 22.04 LTS and ROS 2 Humble only**. Use system Python 3.10 and Humble APIs, package names and launch arguments.
- Read this file and `docs/PICKUP_TESTING.md` before implementation. Inspect the relevant source before relying on a status entry here.
- Preserve existing user changes. Keep generated `build/`, `install/` and `log/` output out of source changes.
- Keep mock operation explicit. Do not represent synthetic observations, placeholder transforms, or successful mock tests as physical hardware validation.
- Preserve plan-only defaults and existing execution, calibration, collision-scene and stop checks when changing motion code.
- After meaningful implementation work, update the status table and append a dated progress entry here. Record what changed, checks actually run, their outcomes, and remaining limitations. Do not mark work verified merely because code or a test exists.
- Keep usage instructions in `docs/PICKUP_TESTING.md` aligned with changed commands. The README contains broader design proposals; those are not all implemented.

## Package layout

Seven active packages: `cablebot_description`, `cablebot_interfaces`, `cablebot_perception`,
`cablebot_mission`, `cablebot_motion`, `cablebot_gripper`, `cablebot_bringup`.
Perception is one D435 RGB-D node (`cable_pose_estimator`); the webcam was removed on
2026-11-04. Acquisition uses upstream RealSense. Removed camera/UI/static-TF/verification/empty-config scaffolds and
unfinished full manipulation controller must not be treated as implemented.
The editable `system_architecture.drawio` and matching PNG show the current architecture;
`docs/ORIGINAL_DESIGN.md` remains a historical proposal.

## Current implemented scope

The mission scans from home with the D435, picks one cable, stops above the port box,
detects the ports, inserts the plug and releases it. Its steps, defined in
`src/cablebot_mission/cablebot_mission/sequence.py`, are:

`home -> scan_workspace -> move_cable -> observe_depth -> open_gripper -> approach -> close_gripper -> lift -> move_fixture -> observe_ports -> move_insert -> pre_insert -> insert -> release -> retreat -> return_home`

`repeat:=true` restarts at `scan_workspace`. Insertion is position-only (no
force sensing or seating verification); see `docs/MOTION_PLANNING.md` section 1b.

## Implementation status

| Area | Source | Current state |
| --- | --- | --- |
| Mission sequencing | `src/cablebot_mission/` | Sixteen-stage D435-only cycle: scan from home (cable, port box), turn above the cable, straight down, grip, straight up, above the box from the scan, detect ports, turn once high above the port, straight descent and position-only 10 mm insertion, release, recede, home. Heading and arm configuration are chosen by testing the straight line first. Twelve cable/box orientations complete on the fake robot with a rendered camera; never run on the real robot, and no real grip or insertion has been performed. Optional FSR control mode now requires CLOSE contact before payload attachment, checks telemetry health during dependent stages, and propagates STOP/REARM; PTY plus synthetic-motion regression passed. |
| Observation recording | `capture.launch.py`, `scripts/record_session.sh` | Camera/perception/mission capture with configured fake/real robot mode, execution disabled and SQLite rosbag topic selection. Synthetic status/static-TF bag check and short physical LifeCam/D435 colour/aligned-depth recording passed; sustained acquisition and calibrated perception remain unverified. |
| Architecture diagram | `system_architecture.drawio`, both PNG previews, `generate_architecture.py` | End-effector branch's seven-package/circular-node layout updated to staging: D435 cable/box/port observations, 16-stage cycle, revised planning and FSR service/action paths, explicit hardware/calibration limits. PNGs embed matching editable XML; source references, geometry, text fit and visual layout checked. Renderer reads the draw.io source and supports `--check`; no runtime/hardware validation from this diagram work. |
| Mock backend | `src/cablebot_bringup/` | Synthetic observations and motion endpoints for isolated mission debugging. |
| Webcam | removed 2026-11-04 | Webcam, `port_locator`, calibration script and `WorkspaceWaypoints` removed. Current diagram and both PNGs now reflect this; `generate_architecture.py` renders the editable source. |
| RGB-D pickup perception | `src/cablebot_perception/` | `scene_detection.py` (ROS-free) finds the box from depth, ports as dark rectangles on its top, cables from dark/label pixels, and direction from the plug. `cable_pose_estimator` publishes `/cable_pose`, `/port_box_pose`, `/port_pose`, live RViz outlines and a debug image in `base_link`. Validated on rendered images (`sim_d435`) only; thresholds, real ports and keyed plug heading are unverified on the real D435. |
| Camera calibration | `cablebot_description/config/workcell.yaml` | Eye-in-hand extrinsic is a team measurement, not a calibration. Measured deployment calibration still required. |
| MoveIt motion | `src/cablebot_motion/src/motion_controller.cpp` | Independent motion endpoint: free-space moves use deterministic IK candidates (no-collision IK from many seeds incl. wrist-rotated and wrist-flipped variants, then a planning-scene validity check, 2π-wrapped) restricted to one arm configuration (home's for a down-pointing tool; wrist up for a horizontal tool via `horizontal_tool_wrist_sign`), then Pilz `PTP` straight joint-space motion or two PTP segments, trying up to 4 same-configuration candidates nearest first, then OMPL `RRTConnectkConfigDefault` on the nearest; pose-goal last. Home = the lab pendant home `[90.63,-93.11,105.63,-102.56,-90.30,90.63]°` (wrist down); tool-down goals use home's configuration, horizontal-tool goals wrist up (`horizontal_tool_wrist_sign: 1`). Cartesian moves (2 mm, min fraction 0.999, 3 % speed, >0.3 rad/step joint jumps rejected), `/motion/named` home target, plans published to `/display_planned_path`, target to `/motion/target_pose`, stop/rearm, held-object attach/remove. Fake execution validated on apt Humble/22.04; real paths and the new home pose require validation on the bench. |
| Representative path (Gateway 2) | `src/cablebot_mission/cablebot_mission/representative_path.py`, `docs/MOTION_PLANNING.md` | Home → Approach → Pick → (grasp) → Lift → Move-to-PC → Align → Retreat → Home through `/motion/*`, targets from workcell TF or `/cable_pose`, plan-only default, `confirm` stepping. Fake execution passes twice consecutively. Real UR5e: all nine stages executed on 2026-11-03 (bag `recordings/gateway2_path3`, restored model); no gripper actuation, and `align` stops above the port, so no pick or insertion was performed. |
| Visualisation | `cablebot_sim.rviz`, `scripts/make_sim_rviz.py`, `cablebot_bringup/pose_markers.py` | Live robot + gripper, scene objects, Cablebot TF frames, detection/target markers, motion target, planned path. Rendered in Xvfb and inspected; GUI on the lab machine not checked. |
| Gripper host | `src/cablebot_gripper/` | FSR implementation integrated from `ros2/end_effector` (`5329fa1`): angle-based OPEN/CLOSE/HOME service, explicit FSR/open-loop sensor selection, CLOSE contact result, STOP/REARM and telemetry watchdog. Existing measured-width/mock action retained. Serial/bench PTY and FSR mission checks passed; no physical USB, force calibration or retained-grip validation. |
| Teensy firmware | `firmware/teensy_gripper/` | Pin-6 servo with A0/pin-14 FSR divider, bounded angle commands, sustained CLOSE contact detector and raw ADC/voltage telemetry. Staging preserves actuation disabled and unset contact threshold; explicit mode selection and REARM required. INA219 cutoffs retired. Native policy checks passed; source branch reports Teensy compilation, not rerun here; flashing, measured contact/travel and physical retention remain unverified. |
| UR5e simulation | `src/cablebot_bringup/launch/pickup.launch.py`, `robot_sim.launch.py`, `scripts/cablebot.sh sim` / `pickup` | Modular mission/camera/perception/gripper bringup with fake-default UR5e and explicit real mode requiring IP/calibration, shared MoveIt models and camera-enabled RViz. Real-mode launch construction passed; physical connection remains unverified. Headless MoveIt planning and default execution rejection passed; RViz launch-argument isolation checked. Camera capture, GUI rendering and trajectory execution remain unverified. |
| Robot/deployment configuration | `src/cablebot_description/`, `src/cablebot_bringup/config/` | `cablebot.urdf.xacro` shared by driver RSP/MoveIt/RViz via a generated wrapper: CAD-based gripper (housing mesh from STEP, housing + jaw-envelope collision, `gripper_tcp`), PC/backplate/port/cable frames and `pc_case`/`backplate` world objects in fake and real mode (port box 200 x 80 x 80 mm, ports on top), eye-in-hand D435 `camera_link` on `tool0` with a 90 x 25 x 25 mm collision body (team-measured offset, side/roll to verify), reference table/safety boxes (fake default; real explicit opt-in). Gripper geometry from team sketches + table touch: 150 mm plate on the flange (46 mm mount stack), 119 x 72 x 86 mm body flush at one plate end, 31 mm fingers at the body's camera-side edge (TCP y +0.0105, frame turned 90 deg so the plug points at the camera side), D435 at the other plate end (y -0.0625, 90 mm side along the depth); 0.163 m flange to bottom. Lateral offsets are reconstructed from the sketch and 150/72 mm; pad centre, finger width and PC/port poses are placeholders. |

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
# CLI dispatch regression; fake ros2 executable, no hardware.
/usr/bin/python3 tests/test_cli_routing.py
# ROS mock integration; starts mock nodes in DDS domain 87.
/usr/bin/python3 tests/test_mock_mission.py
# Serial host integration; pseudo-terminal in DDS domain 88, no Teensy.
/usr/bin/python3 tests/test_gripper_serial.py
# Serial transport and native MCU policy; no ROS graph or hardware.
/usr/bin/python3 tests/test_gripper_transport.py
/usr/bin/python3 tests/test_gripper_firmware_policy.py
# Shell script syntax and patch whitespace.
bash -n scripts/*.sh
git diff --check
```

Run the ROS integration tests separately because they configure their own domains.
These tests do not establish calibration accuracy, collision-free physical motion,
camera availability or working Teensy motor firmware. Record hardware testing separately.

## Outstanding work

- Configure and compile the Teensy servo/FSR implementation for the exact servo and mounted sensor; measure safe travel/contact thresholds, validate physical behaviour and retained grip. Firmware detaches PWM on contact; FSR contact is not continuous retention or insertion-force feedback.
- Measure camera extrinsics, table calibration, fixture registration and gripper TCP; validate pickup orientation.
- Provide deployment robot/fixture geometry and validate collision scenes and controller selection.
- Exercise Humble fake-hardware simulation, MoveIt trajectory execution and both real camera streams end to end.
- Validate real pickup and transfer incrementally using the testing guide.
- Implement insertion/contact monitoring and seating verification before extending mission completion beyond staging.
- Measure gripper jaw envelope/TCP, PC/backplate/port poses and held-plug geometry (`gripper.yaml`, `workcell.yaml`, `bringup.yaml`), then run the Gateway 2 real UR5e procedure in `docs/MOTION_PLANNING.md`.
- Extend the implemented mission/motion endpoints as needed; removed UI, verification and full manipulation scaffolds are not working features.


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


### 2026-10-20 — Full-image cable / box shape observation

- Replaced webcam cable/fixture regions with full-image rotated-rectangle shape classification: elongated components are cable candidates, compact filled components are fixture candidates. Unknown shapes or multiple candidates block waypoint selection. Added tunable webcam aspect/fill thresholds and candidate debug labels.
- D435 black mode searches the full image for a single cable-shaped component, ignoring compact fixture candidates and rejecting unknown shapes or multiple cables. Connector type remains unknown, so the mission still rejects autonomous pickup. Marker mode and motion gates remain unchanged.
- Updated ignored local bringup configuration to remove fixed regions, and aligned the testing guide. Ten algorithm tests passed, including rotated cables, swapped positions, duplicate cable rejection, ambiguous shapes, clipping and depth checks. Both perception packages rebuilt successfully under Humble; whitespace check passed.
- No live camera or physical motion validation performed. Curled cables, touching objects, shadows, elevated box parallax and actual thresholds remain limitations requiring observed-image evaluation.


### 2026-10-24 — Consolidate packages by subsystem

- Reduced 14 packages to six. Combined webcam scene and RGB-D perception into `cablebot_perception`; renamed mission, motion and gripper packages to `cablebot_mission`, `cablebot_motion` and `cablebot_gripper`. Preserved existing full-image perception changes, node names, topics, parameter keys and motion gates.
- Removed unused camera/static-TF/UI/verification/description/MoveIt-config scaffolds, historical stub launch and unfinished full manipulation controller. Reserved interface definitions remain available. Standardised webcam acquisition on V4L2; standalone shortcut translates legacy `-p device:=...`. Updated launch dependencies, CLI commands and tests.
- Replaced the main README with current operation/package ownership; archived the broader proposal in `docs/ORIGINAL_DESIGN.md`, explicitly labelled the old diagram/generator historical, and updated the testing/config guides with migration instructions. No calibrated transforms or deployment geometry were fabricated.
- Initial build encountered stale generated `stubs.launch.py` links. Backed up generated build/install/log output to `/tmp/cablebot-pre-refactor-_v13hgfs`, then clean-built all six packages successfully under Humble. Old generated outputs were not added to source changes.
- Passed ten algorithm/state tests, four CLI-routing tests, three configuration tests, four real/fake/capture launch-construction tests, mock mission integration (manual/action/failure/cancel) and pseudo-terminal serial host integration. ROS launch/integration checks ran outside the sandbox for log/DDS access. Verified installed executables and five CLI launch shortcuts with `--show-args`; Python compilation, shell syntax and whitespace checks passed.
- No live camera acquisition, GUI, MoveIt trajectory execution, Teensy motor control or physical robot operation was tested. Port identification/insertion remain unimplemented, and physical calibration/collision/firmware limitations remain.


### 2026-10-24 — Remove redundant script entrypoints

- Removed `scripts/setupSimWithCameras.sh` and `scripts/open_debug_terminals.sh`; use `scripts/cablebot.sh pickup webcam_device:=...` and separate `mock`, `status`, `next` terminals instead. Removed the obsolete root architecture generator while retaining the explicitly historical design document/diagram assets.
- Updated README, testing commands and the simulation status source; retained distinct environment, recording/preflight, calibration and RViz-generation tools. Corrected the current mission sequence source path in this file.
- Four CLI-routing checks, syntax checks for every remaining shell script, active-reference audit and `git diff --check` passed. No ROS nodes, camera acquisition, GUI or physical hardware were run; motion and recording behaviour were not changed.


### 2026-10-24 — Refresh editable system architecture diagram

- Replaced the old proposal diagram with the six-package ROS 2 layout and updated its matching PNG preview, including embedded editable draw.io XML. Shows upstream camera acquisition, both perception nodes, mission/operator endpoints, motion services, gripper action/state, MoveIt/UR/serial boundaries, TF requirements and explicit mock backend ownership.
- Marked D435 port identification and reserved full-manipulation/verification interfaces unimplemented; documented staging-only completion and outstanding calibration/firmware limitations. Updated README/testing links and clarified that the archived proposal differs from the current diagram.
- Checked labels against source/interface definitions; passed XML parsing, unique IDs, parent/edge references, six-package inventory, interface-label and embedded PNG/XML equality checks. Visually inspected the PNG and corrected header/text fit; `git diff --check` passed. No ROS nodes, camera/robot hardware or GUI draw.io application were run.


### 2026-10-24 — Restore architecture diagram visual style

- Restyled the current six-package draw.io diagram to match the previous visual conventions: green circular nodes inside purple package containers, yellow interface boxes and blue upstream boundaries. Moved node descriptions outside circles and rerouted connectors. Preserved current interfaces and explicit planned/mock limitations.
- Updated matching PNG and embedded editable XML. Visually inspected layout; checked equal circle dimensions, package parents, six-package inventory, edge references and PNG/XML equality. `git diff --check` passed. Documentation-only change; no ROS nodes or hardware run.


### 2026-10-24 — README at-home planning guide

- Added a concise hardware-free fake-UR5e/MoveIt/RViz launch, CLI planning example and optional fake execution instructions to README. Explicitly disables cameras, perception, mission and gripper, preserves plan-only defaults, and distinguishes simulated scene assertions from physical validation and mock mission behaviour.
- Checked documented options against existing launch/CLI definitions and shell-parsed README bash examples; `git diff --check` passed. Documentation only; no ROS nodes, GUI or hardware tests run.


### 2026-10-24 — High-level Teensy servo commands and INA219 telemetry

- Added gated `/gripper/control` OPEN/CLOSE/HOME service, STOP/REARM services and CLI shortcuts; your Arduino firmware owns positions and timing. Added `GripperControl` and `GripperTelemetry` interfaces. A single background serial reader handles idle/interleaved telemetry and matching replies; host reports stale telemetry and requires explicit command completion rather than ACK alone.
- Replaced MCU skeleton with configurable Arduino reference using servo pin 6 and INA219 SDA18/SCL19/3.3V logic with external servo PSU. Includes bounded command windows, serial/USB stop, latched fault/rearm, direct-register voltage/current/power reporting and current/voltage/read/range checks. Defaults refuse actuation until pulses, shunt and limits are configured. HOME is a pulse reference, not measured homing; detaching PWM does not disconnect supply or guarantee physical stop/hold. Full jaw-width MOVE remains explicitly unsupported by this firmware.
- Preserved the existing measured-width/grip action and mission gates; high-level commands do not fabricate width, object contact or retention. Added firmware/wiring/protocol/bench guide, README/testing/config updates, recorder gripper topics and current circular-node diagram updates.
- Full six-package Humble build passed; selected interfaces/gripper/bringup rebuild passed. Passed five CLI tests, three transport tests, one native C++ policy harness, ten perception/state tests, three bringup configuration tests, four real/fake/capture construction tests, expanded PTY serial integration and mock mission regression. PTY integration covers idle/interleaved telemetry, OPEN/CLOSE/HOME, ACK-only rejection, REARM, legacy action replies, timeout/STOP, cancellation and stale telemetry. Initial PTY run exposed terminal echo in the test harness; set the PTY raw before synthetic streaming and rerun passed.
- Python compilation, all shell syntax, diagram XML/embedded PNG checks and `git diff --check` passed. DDS integration ran outside sandbox; no physical devices were accessed. Teensy toolchain is absent: whole-sketch Teensy compilation, flashing, servo pulse calibration, I2C/electrical accuracy/timing, cutoff behaviour and physical gripping remain unverified. Native policy testing is not MCU validation. Exact servo identification/supply and measured position/retention feedback remain required for autonomous pickup.


### 2026-10-24 — Reference robot/table model, simulation boundaries and tool stub

- Added populated `cablebot_description` (seventh package): upstream UR5e wrapper, attributed unchanged Burger Bot table mesh/material, reference table pose/collision box and optional orange end-effector/TCP placeholder. Pinned source commit `2978263ea83b0ee9cd9fb49e23a5c799b5f3a8c2`; recorded upstream mesh license/provenance separately. No burger tool model or camera registration copied.
- Transcribed the exact backWall, sideWall, frontWall and ceiling BOX dimensions/centres in `world` from the reference planner. Fake mode defaults to reference visuals plus five MoveIt world objects and a folded initial state below the ceiling; shared model/settings go to driver, MoveIt, motion endpoint and RViz. Real mode remains upstream empty-arm, auto scene off, and rejects explicit simulation/stub settings. `simulation_scene:=false` restores upstream fake model/startup.
- Added a scoped scene-loader node in bringup and required-scene-object checks before motion planning/execution. Applying the scene preserves attached objects and other world IDs, does not enable execution and does not assert physical scene readiness. The optional stub is unmeasured and disabled by default; its fixed mounting contact alone is excluded as adjacent wrist_3_link/stub geometry in generated SRDF.
- All seven packages built successfully. Passed four new model/geometry/launch tests, three central-config tests, four real/fake/capture construction tests, five CLI tests and ten perception/state tests. Outside sandbox in isolated DDS domain 97, headless fake integration passed with both default empty tool and optional stub/TCP: five collision objects present, initial state valid, free-space plan successful without execution, wall target rejected, default execution rejected and missing ceiling rejected. Initial optional-stub check found mounting self-contact; corrected only the adjacent mounting pair, then rerun passed.
- Updated README, pickup testing/config guide and seven-package circular-node diagram. Python/shell syntax, reference mesh identity, XML/embedded PNG equality and whitespace checks passed. Reference access initially hit an automatic approval-review timeout; the permitted retry downloaded the public source successfully. No trajectory execution, GUI rendering, real robot, camera or physical gripper testing performed. Reference scene dimensions, folded pose and placeholder tool are simulation aids, not measured deployment calibration or certified safety functions.


### 2026-10-24 — Align script entrypoints and guides with simulation description

- Added `scripts/cablebot.sh sim` as the hardware-free entrypoint for fake UR5e, reference table/boundaries and RViz. Explicit CLI defaults override local real/device settings; conflicting robot mode or camera/perception/mission/gripper enable options are rejected. Plan-only, tool0 and stub-off remain defaults; documented overrides support the optional uncalibrated tool/TCP, fake execution, headless mode and upstream-scene fallback.
- Updated README, pickup testing and description guide with succinct sim commands and scene-load readiness instructions. Updated RViz generator to explicitly use world and show MoveIt scene geometry. The headless integration test now exercises the sim entrypoint itself.
- Eight CLI-routing tests passed (including fake-only guards and simulation overrides). Checked generated RViz scene/camera settings, documented shell examples, actual `sim --show-args`, all shell syntax and whitespace. Headless fake-only integration in DDS domain 97 passed: five objects, valid start, plan-only success, wall rejection, default execution rejection and missing-object rejection. No GUI, trajectory execution or physical devices tested.


### 2026-10-24 — Camera-free table visual mesh

- Inspected OBJ groups and rendered assembly/component previews. Created `Table_camera_free.obj`, removing the D435 body (`Body1:6`), overhead camera wire (`Body13`) and both camera mounting/bracket pieces (`Body1:5`, `Body2`). Retained the table, aluminium support frame, monitor and other cables. Original `Table.obj`/materials retained; default simulation Xacro now uses the derivative.
- Compacted face indices without changing surviving coordinates, winding or materials. Updated main/description READMEs and third-party provenance with removed groups and further mesh-editing/restoration instructions. No collision-scene dimensions, robot kinematics, camera launch or perception interfaces changed.
- Description package rebuilt successfully (colcon reported the already-sourced workspace overlay). Four description/scene construction tests passed. Validated exactly the four intended groups removed, surviving face geometry/material identity, index bounds and full vertex referencing; visually inspected before/after renders. `git diff --check` passed. No RViz GUI, robot motion or hardware tested; this is a visual mesh edit only.


### 2026-10-25 — Gateway 2 motion planning, gripper/workcell model and visualisation

- Added `cablebot.urdf.xacro` (end_effector none/stub/gripper, table_visual, workcell) with legacy sim/stub wrappers unchanged in content. Robot launch now writes a small xacro wrapper so the UR driver's robot_state_publisher, MoveIt, motion endpoint and RViz use one identical model in fake and real mode.
- Gripper: housing visual exported from `gripper/CAD/CustomEndEffectorHousing.step` (UR 50 mm PCD, back face on flange), housing + jaw-envelope collision boxes, `gripper_tcp`; only touching pairs disabled in SRDF. Jaw envelope/TCP/clocking are placeholders (`gripper.yaml measured: false`). Mount insert not modelled (ambiguous CAD placement).
- Workcell: `workcell.yaml` drives PC/backplate/port/cable URDF frames + visuals and `pc_case`/`backplate` MoveIt world objects (scene loader accepts several files); camera mount TF published only when `calibrated: true`. Real mode now allows the gripper, workcell and explicit `simulation_scene:=true`; stub stays fake-only.
- Motion: RRTConnect planner/attempts/time params, collision-free `/compute_ik` goal seeded from current joints (fixes long wrist-unwinding paths; e.g. approach 78 s → ~3 s at equal scaling), pose-goal fallback, denser OMPL edge checks (0.002), Cartesian step/min-fraction/speed params, `/motion/named` + `MoveToNamed.srv`, trajectory/target publishing. Fixed: detaching the held connector left it as a world object colliding with the jaws (now removed). Fixed: launch dict/-p overrides lost to node-specific pickup_config entries (now a later node-specific file); velocity override capped at 0.3 in real mode.
- Representative path node, `pose_markers` node, RViz displays/view, CLI `home`, `home-move`, `demo`; `docs/MOTION_PLANNING.md` with measurement and real UR5e procedure.
- Checks actually run (RoboStack ROS 2 Humble, MoveIt 2 and UR packages on Ubuntu 24.04 container, not the lab's apt Humble on 22.04): full colcon build of seven packages; offline suites `test_motion_description` (10, new), `test_simulation_scene` (4), `test_real_bringup` (4, calibration path now resolved via ament index), `test_bringup_config` (3), `test_cli_routing` (9), `test_pickup_units` (10), gripper transport/firmware policy; ROS-graph `test_mock_mission`, `test_gripper_serial`; `test_simulation_planning` with and without stub (via direct `ros2 launch`, as `cablebot.sh` requires 22.04); new `test_representative_path_sim` (fake execution of all nine stages twice, target inside PC rejected, start state valid, TF frames present). RViz rendered under Xvfb and screenshots inspected. Shell syntax and `git diff --check` passed.
- Not validated: real UR5e connection/execution, apt Humble package versions, RViz on the lab GPU, physical gripper geometry, measured workcell poses.

### 2026-10-25 — Full mission cycle with upward-facing ports

- Workcell default changed to a 15x16x10 cm fixture with the backplate facing up (port +z = down); jaw envelope narrowed along the plug (30 mm) so 13 mm of plug protrudes for a 10 mm insertion. Both placeholders until measured.
- Mission: added `home`, `pre_insert` (port frame by detected type; free-space move rotates the TCP via `port_grasp_rpy`, then Cartesian align), `insert` (plug-only contact, 1 % speed, 10 mm), `release` (open, remove held box, revoke contact), `retreat` (30 mm up, back to waypoint 2), `return_home`, optional `repeat` (ends when no cable observed). Shared pose helpers in `geometry.py`.
- Motion: `/motion/insertion_contact` (full-ACM round trip, only held_connector vs `insertion_contact_objects`), `MoveToPose.follow_up` (IK branch chosen at the end of the following straight line; fixed wrist-table collision on descent), `MoveToPose.velocity_scale` (slower only). Mock backend: `/motion/named`, `/motion/insertion_contact`, synthetic port TF, `serve_motion:=false` observation-only mode.
- Checks run (RoboStack Humble container): offline suites incl. 11 description/geometry tests and the updated sequence unit tests; mock mission integration (14 stages, failure/cancel); fake-hardware MoveIt: full mission by manual stepping and by action, repeat mode ending after the second observation, contact gating (without permission the descent stops at 25 % at the backplate; with it 100 %), representative path x2; RViz close-up of the seated pose inspected.
- Not validated: real insertion forces/jamming tolerance, measured port/TCP geometry, real gripper, real robot.

### 2026-10-26 — Shortest-path free-space motion (Pilz PTP, nearest IK, work-branch home)

- User reported the fake-UR5e demo moving with unnecessary joint turns. Measured every planned trajectory headless (isolated DDS domains 61/62). Baseline: about 50 rad joint travel per demo cycle, RRTConnect detours of 4–8 rad per move, a full `wrist_3` turn, and intermittent planning/execution failures on repeated runs.
- Root causes found by probing `/compute_ik` and `/check_state_validity`: (1) RRTConnect paths are random, not shortest; (2) the old home `[-90,-90,-90,-90,90,0]°` is on the opposite elbow/wrist branch from every pick/insert pose, where the pre-grasp collides (upper arm vs backWall), so every home↔work move swung the elbow about 4 rad and flipped wrist 2 by π; (3) the 5 ms KDL timeout made IK restart from random seeds; (4) `mock_backend` waypoints had quaternion (1,0,0,1) (message default `w=1`), a sideways tool that forced an odd branch for the whole mission. Real `port_locator` already publishes (1,0,0,0).
- Changes: move_group loads `ompl` (default) and `pilz_industrial_motion_planner` pipelines plus Pilz Cartesian limits (Pilz optional at launch; added `exec_depend`). Motion endpoint: nearest-IK selection with 2π wrapping and current/base-aimed/home seeds (follow-up target chosen nearest to the line end), Pilz PTP, two-segment PTP via base-turn/reach-first, OMPL fallback, absolute Cartesian joint-step check (`cartesian_max_joint_step` 0.3 rad). KDL timeout raised to 0.05 s. Home and fake initial pose changed to `[0,-90,90,-90,-90,-90]°` (TCP about [0.49, 0.13, 0.41] m, tool down). Mock waypoint quaternion fixed. New parameters documented in `bringup.yaml` and `docs/MOTION_PLANNING.md` section 1a.
- Measured after (demo, `velocity_scale:=0.5`): about 17 rad per cycle with zero detour on every free-space move; approach 1.3 s (was 5.8–8.1 s), move_to_pc 1.9 s, return_home 2.4 s (was 5.9–8.3 s); repeated runs identical. Full 14-stage mission in `test_representative_path_sim`: 17 free-space moves, all PTP, no RRT.
- Checks run on Ubuntu 22.04 apt Humble (MoveIt 2.5.10, Pilz 2.5.10): full seven-package build; `test_motion_description` (updated for the multi-pipeline config), `test_simulation_scene` (initial pose updated), `test_bringup_config`, `test_real_bringup`, `test_cli_routing`, `test_pickup_units`, gripper transport/firmware policy; ROS-graph `test_representative_path_sim` (demo twice and full mission), `test_simulation_planning`, `test_mock_mission`, `test_gripper_serial`. All passed. Not a git checkout, so `git diff --check` was not run.
- Remaining: in roughly one of four repeated fake demo runs, `joint_trajectory_controller` aborts mid-trajectory with a 0.2 rad state-tolerance error. This happened before the change too, with RRT and with PTP plans. Fake hardware echoes commands and no planner discontinuity was found, so it is attributed to non-real-time control-loop stalls on this VM (RT scheduling unavailable); not confirmed. The new home pose, Pilz behaviour on the scaled controller and all real paths are unverified on the physical UR5e. Check home clearance on the bench before the first real run.

### 2026-10-27 — Real UR5e live visualisation and D435 USB bandwidth settings

- User connected the VM to the lab UR5e network: second adapter 192.168.0.77/24, robot 192.168.0.100 answered ping. `ur_calibration` is not installed, so `config/local/ur5e_calibration.yaml` holds the NOMINAL `ur_description` UR5e kinematics, labelled in the file. Replace it with extracted calibration before accurate positioning.
- The user ran real-mode pickup (cameras/perception/gripper/mission off). The driver reported "Robot connected to reverse interface"; the user's terminal showed `/joint_states` at about 499.7 Hz with RViz running. This is the first physical connection: the live-state display was observed, but no motion was commanded or executed.
- D435 timed out ("Frames didn't arrive within 5 seconds"). `lsusb -t` showed it at 480M on the VM's USB 2 (ehci) controller; the host is aarch64 (Apple Silicon Parallels). No webcam was attached to the VM. Added `d435_color_profile`/`d435_depth_profile` (driver default `0,0,0`) to `d435.launch.py`, the `pickup.launch.py` whitelist, `bringup.yaml` and `test_bringup_config.py`. Created ignored `config/local/bringup.yaml` (full copy; real mode, nominal calibration, simulation scene on, D435 on, webcam/perception/gripper/mission off, execution off).
- Checks: bringup build; `test_bringup_config`, `test_real_bringup`, `test_cli_routing` passed; `d435.launch.py --show-args` lists the new arguments; the local config evaluates to the intended values. Not yet verified: D435 streaming on USB 3 or with the reduced profiles, webcam acquisition, and the RViz camera panels.
- Webcam follow-up (same day): LifeCam Studio attached to the VM (EHCI, 480M); D435 moved to xHCI at 5000M and streamed at about 26 Hz in RViz (user-reported `topic hz`). The webcam node published nothing. Raw `v4l2-ctl` capture worked for YUYV 640x480, YUYV 320x240 and MJPG, and `v4l2_camera_node` streamed at about 30 Hz with `/dev/video6`, but failed with "Failed mapping device memory" on the `/dev/v4l/by-id/...LifeCam...` symlink (contains `®`). `webcam.launch.py` now resolves `webcam_device` with `os.path.realpath`; verified with the launch file and the by-id path in isolated DDS domain 66 at 30.0 Hz. Config/CLI/real-bringup tests passed. Local config points at the LifeCam by-id path with the webcam enabled. Not yet seen: the user's RViz webcam panel in the integrated launch.

### 2026-10-27 — Home pose set to the lab UR5e pendant home

- The user read the pendant home joint angles `[-1.43, -75.00, 90.00, -104.97, -90.00, 0.00]°`. The pendant's Cartesian readout (118.35, -591.47, -66.85 mm) is in a different reference frame (90° rotated, 0.44 m z offset relative to ROS `base_link`), so joint angles were used. Set `named_targets.home` in `bringup.yaml` and `config/local/bringup.yaml`, the motion_controller default and the fake initial pose to `[-0.0250, -1.3090, 1.5708, -1.8321, -1.5708, 0.0]` rad.
- Checks in isolated fake sim (DDS domain 68): pose collision-free (`/check_state_validity`), flange about [0.592, 0.119, 0.372] m and TCP about [0.592, 0.119, 0.297] m, tool down. Fake execution of `home` and the demo twice: all stages OK, identical runs, 9 PTP / 0 RRT plans. My first attempt was invalid: four earlier `setsid` test launches in domain 67 had kept running and answered each other's requests. They were stopped by domain-filtered process selection, and the rerun used domain cleanup. Real execution not yet performed.

### 2026-10-27 — Real UR5e execution timed out under the pendant speed slider

- First real `home-move` (execute, `velocity_scale` 0.1, pendant slider about 20 %): Pilz PTP planned and the scaled JTC accepted the goal, then move_group cancelled it after 1.8 s ("Controller is taking too long to execute trajectory", status TIMED_OUT). The robot moved part of the way and stopped. The scaled controller stretches execution time by the pendant speed, and MoveIt's duration monitoring does not account for that. Upstream `ur_moveit_config` disables it for the same reason.
- `robot_sim.launch.py` now sets `trajectory_execution.execution_duration_monitoring` to false in real mode only; fake mode keeps it. Added assertions for both modes to `test_real_bringup.py`. Rebuilt and ran tests (see the following line). Real re-execution not yet performed.
- Checks: bringup build; test_real_bringup, test_motion_description, test_bringup_config, test_simulation_scene passed.

### 2026-10-27 — Home pose updated to the new pendant home

- The user gave a new pendant home `[90.63, -93.11, 105.63, -102.56, -90.30, 90.63]°` = `[1.5818, -1.6251, 1.8436, -1.7900, -1.5760, 1.5818]` rad. Pendant pose (458.06, 137.10, -36.40 mm) agrees with ROS FK: flange at [-0.138, 0.458, 0.402] m. Pendant x = ROS y, pendant y = -ROS x, z offset about 0.44 m, the same as the earlier reading. Updated `bringup.yaml`, `config/local/bringup.yaml`, the motion_controller default, the fake initial pose and the docs.
- Isolated fake sim (domain 69, cleaned up afterwards): pose collision-free, tool down; `home` plus the demo twice all OK, identical, 9 PTP / 0 RRT; return_home 2.6 s at scale 0.5. Not yet executed on the real robot.
- Checks: motion/bringup/description rebuild; test_simulation_scene (start elbow updated), test_motion_description, test_bringup_config, test_real_bringup passed.

### 2026-10-30 — Gripper length from a real table-touch reading

- The user mounted the gripper on the lab UR5e and touched the gripper bottom to the table: pendant (265.08, -254.80, -275.51) mm. Using the pendant-frame mapping fitted to both home readings (ROS x = -pendant y, ROS y = pendant x, ROS z = pendant z + 0.4386 m; the two readings agree within 0.5 mm), the flange was at about [0.255, 0.265, 0.163] m in base_link. With the robot base on the table (model table top at -0.0015 m), the gripper bottom is 0.163 m from the flange face (placeholder was 0.085 m).
- `gripper.yaml`: jaw envelope now spans tool0 z 0.023–0.163 (size z 0.140, centre 0.093); TCP z 0.075 → 0.153 (10 mm above the bottom; pad centre still to be measured). Jaw width/depth, mount yaw and pad centre remain placeholders; `measured: false` kept.
- Assumptions, not verified: the pendant TCP setting was the bare flange (as for the home readings), and the tool was vertical at contact. A ruler check of flange face → gripper bottom (expect about 163 mm) is still needed.
- Checks: description rebuild; `test_motion_description`, `test_simulation_scene`, `test_real_bringup` passed; `test_representative_path_sim` passed (start state valid, demo twice all OK, full 14-stage mission complete, 17 PTP free-space moves; the single RRT plan is the intended inside-PC rejection). No real execution with the new geometry yet.

### 2026-10-30 — Eye-in-hand D435 camera frame

- The team confirmed the D435 is mounted on the gripper, with measured camera → gripping point (0, +105, -75) mm with the gripper pointing down. Expected behaviour (team): webcam waypoints → waypoint 1 → D435 type/grasp → pick → waypoint 1 → waypoint 2 → hardcoded URDF ports → insert → release → up/back → next cable or home, repeat. This matches the existing 14-stage mission.
- `workcell.yaml`: `camera_link` now on parent `tool0` at [0, 0.105, 0.078] (0.153 TCP - 0.075), rpy [0, -pi/2, 0] (optical axis along the tool), `calibrated: true`, so TF is published. The mission's `grasp_in_base` already transforms detections with TF at the image stamp. The tool +y sign and the camera roll are interpretations to verify; the procedure is in `docs/MOTION_PLANNING.md` section 3, item 4. `test_motion_description` now asserts camera publication and parent follow `calibrated`.
- Checks: description rebuild; xacro shows the camera joint parent tool0 with and without the gripper model; `test_motion_description`, `test_simulation_scene`, `test_real_bringup` passed. Fake sim (domain 70) at home: camera 0.074 m above and 0.105 m beside the TCP, optical axis (0.01, 0.00, -1.00) in base_link. Not verified on hardware: side, roll and detection accuracy. `pickup_orientation_calibrated` remains false.

### 2026-11-01 — Flat-cable pickup and vertical insertion into the top-face port box

- Team input: cables lie flat on the table and are gripped from above, the gripper hangs off a plate on the flange with the D435 beside it (photo), and the port box (CAD) is 200 x 80 x 80 mm with USB-A and RJ45 ports on its top face. The existing `port_grasp_rpy` rotation already turns a horizontally held plug to point down. Gaps fixed: the box model; the grasp ignored the cable's direction; the grasp could drive the finger tips into the table; the D435 had no collision geometry; IK picked different arm branches between identical runs.
- `workcell.yaml`: box 0.08 (x) x 0.20 (y) x 0.08 m at [0.475, 0.30, 0.04], long side facing the robot; top plate at z 0.08; ports on the centre line at local y -0.05 (USB-A, base y 0.35) and +0.05 (RJ45, base y 0.25), wide side along the box length. Box position and port positions are placeholders. Camera entry gained `collision` (90 x 25 x 25 mm + 2 mm margin), drawn by the workcell xacro; `robot_sim.launch.py` disables collision checks between the camera body and wrist_3/gripper links.
- Mission/demo: `geometry.pick_tool_q`/`plug_tip_yaw`; with `orientation_resolved` the grasp turns to the plug tip direction (detection +x), otherwise the fixed `tool_quaternion` applies; the TCP is clamped to `grasp_min_tcp_height` 0.012 m. Mock backend gained `orientation_resolved`/`cable_yaw`.
- Motion endpoint IK: per-seed IK without collision checking (deterministic), then `/check_state_validity`; collision-aware random IK only as fallback; extra wrist-rotated seeds; elbow-flip penalty; up to 4 IK candidates are tried with PTP before OMPL. Before this, identical demo runs chose different arm branches (base -104 deg vs +39 deg) once the camera body existed, and one flat-cable mission chose a valid but blocked posture and failed.
- Checks: rebuild; offline `test_motion_description` (new flat-plug grasp/insertion geometry and camera-collision/ACM tests), `test_simulation_scene`, `test_real_bringup`, `test_bringup_config`, `test_pickup_units`, `test_cli_routing`, gripper transport/firmware policy; ROS `test_representative_path_sim` (twice before the final IK change, once after: demo x2 identical, all PTP, full mission complete), `test_simulation_planning`, `test_mock_mission`, `test_gripper_serial`; all passed. Scratch flat-cable mission harness in fake sim (domain 71) with orientation_resolved detections: USB-A at +34 deg (pre_insert_height 0.03 and 0.08), RJ45 at -126 deg with too-low z 0.005 (clamped to 0.012), and USB-A at +150 deg. All seated the plug pointing straight down (direction (0,0,-1)), 10.0 mm deep, at most 0.01 mm off the port centre, gripper body toward the robot, grasp yaw error 0.00 deg. USB-A +34 deg needed one RRT plan (pre_insert: the straight wrist rotation would sweep the D435 body into the forearm).
- Not verified: real cable yaw from the D435 (perception currently sets `orientation_resolved: false`), real box/port positions and port opening orientation, plug face-up/down (USB-A tongue, RJ45 latch), jaw width, and the camera's real mounting height. The photo suggests the D435 sits near the plate, closer to the flange than the measured 75 mm above the grip point implies; this affects the camera collision body.

### 2026-11-01 — Camera side, cable position and twist-free joint paths

- Team review of the flat-cable simulation: the D435 was on the wrong side, and the joints "twisted" in ways a real program would not. Camera moved to tool -y (`camera_link` [0, -0.105, 0.078]). Demo/test cable pick moved to [0.25, 0.25, 0.02]: between the robot base and the port box, on the table centre line (y about 0.25 between the walls).
- Measured executed joint travel per mission stage from `/joint_states` (scratch harness, fake sim, domain 72). Baseline 31-39 rad per cycle: move_cable spun wrist 3 2.75 rad to a fixed waypoint heading; lift undid the approach's wrist-3 turn (3.14 + 3.14); pre_insert flipped wrist 2 by 2.46 rad next to the box; return_home flipped it back. An all-solution IK probe (8 UR solutions) showed that a horizontal gripper 10 cm above the table with the elbow up is only collision-free with the wrist up (wrist down puts wrist 1 into the table), while home and pickup are wrist down, so one wrist re-orientation per direction is required by the geometry. Inserting from the far side would avoid it only with a nearly straight arm (elbow 0.41 rad).
- Changes. Mission: `keep_orientation` for waypoint moves (the tool turns only with the base; falls back to the waypoint orientation without TCP TF, as in the pure mock); `move_fixture` takes the insertion orientation at waypoint 2; retreat stays horizontal. A 180-degree grasp variant (`grasp_flipped`) was tried and is disabled: it never reduces rotation over a full cycle because home's wrist 3 is fixed. Motion: wrist-flipped seeds, configuration penalty by elbow sign and sign of sin(wrist 2), `preferred_elbow_sign`/`preferred_wrist_sign` (0 = home), `horizontal_tool_wrist_sign` (1 in bringup.yaml), alternatives limited to the best configuration. A whole-cycle wrist-up preference was tried and rejected: it moved the flip to the pickup above the table.
- Result (same harness, 7 cases: USB-A yaw 0, 0.6, -2.2, 2.6, -1.0 and RJ45 1.2, -2.8): every mission passed; 18-25 rad per cycle; near-cable and near-box stages have no flips (pre_insert 1.6-2.2 rad, retreat 1.6-1.7 rad); the wrist re-orientation happens only in move_fixture (wrist 2 2.27 rad, high) and return_home; wrist 3 at approach follows the cable direction (up to about 2.7 rad). Two cases used RRT in move_fixture (detour 1.2-2.6 rad).
- Checks: rebuild; all 8 offline suites pass; ROS `test_representative_path_sim` (demo x2 identical, full mission complete), `test_simulation_planning`, `test_gripper_serial` pass; `test_mock_mission` failed after the keep_orientation change (no TCP TF in the pure mock), was fixed with the fallback, and passed on rerun. Not verified: real robot motion, the real camera side/roll, and whether a wrist-up home (same TCP pose) would remove the remaining re-orientation.

### 2026-11-01 — Real gripper body dimensions; top-port insertion now blocked

- Team CAD: gripper body 119 x 72 x 86 mm, 117 mm including the two fingers (so fingers 31 mm). With the measured 0.163 m flange-to-bottom, the mount stack is 0.046 m. `gripper.yaml`: `housing_collision` = mount stack (z 0-0.046), new `body_collision` 0.121 x 0.074 x 0.086 at z 0.089 (fingers assumed to close along the 72 mm side, so 119 mm runs along the plug), `jaws_collision` now only the fingers (z 0.132-0.163, x/y still placeholders). `cablebot_gripper.xacro` adds optional `gripper_body_link`; `robot_sim.launch.py` disables collision checks between adjacent tool links and the camera.
- Result: the full mission fails at `pre_insert` ("Planning failed"). An all-solution IK probe of the insertion pose shows all 8 UR solutions collide `gripper_body_link` with `pc_case`/`backplate`. Geometry: the body face is 21 mm behind the TCP and hangs about 60 mm below it, while the ports are 40 mm from the box's robot-side edge. Representative path (stops 4 cm above the port) still passes twice; `test_representative_path_sim` therefore fails at the mission part. `test_motion_description`, `test_simulation_scene`, `test_real_bringup` pass.
- Resolution needs a team design decision: ports on the top face no more than about 15 mm from the robot-side edge; or ports on the robot-facing side wall within about 18 mm of the top edge (horizontal insertion, no wrist re-orientation); or fingers of at least about 55 mm.

### 2026-11-01 — Edge-mounted fingers, 150 mm plate, wrist-up home: twist-free insertion

- Team sketches: the fingers hang at one edge (the camera side) of the 72 mm body and span its 119 mm depth; the plug points toward the camera side; for insertion the gripper turns 90 deg so that side faces down and the body lies above the box (resolves the earlier body/box conflict). Team: the plate is 150 mm, the body 72 mm at one end, the D435 in the remaining space. Modelled (flange assumed at the plate centre): plate box 0.121 x 0.152 x 0.046; body centre y +0.039; fingers y +0.003..+0.018; TCP [0, 0.0105, 0.153] with yaw pi/2 (TCP -x = plug tip = tool -y), so the mission/motion code works unchanged in the TCP frame; D435 at [0, -0.0625, 0.078], rpy [0, -pi/2, -pi/2] (90 mm side along the depth). The team's "105" matches camera to body centre (101.5 mm), not camera to finger (73 mm).
- Intermediate findings (fake sim, domain 72): with the camera modelled 124 mm out, every insertion IK solution put the D435 into the table and the forearm into the camera. After the plate fix all missions completed, but with 33-78 rad and RRT detours: waypoint 2 (0.15 m in front of the port) has no elbow-up solution for a horizontal gripper, and the down/horizontal transitions flipped the wrist. Mission changes: `move_fixture` goes to a staging pose straight above the port (waypoint 2 height or `staging_clearance` 0.10 m above pre-insert) with `follow_up`; `pre_insert` is a Cartesian descent from there; `retreat` returns to the staging pose.
- Wrist-up home: IK of the pendant home's flange pose with elbow up / wrist up gives [1.5818, -1.1588, 1.2864, 1.4424, 1.5760, -1.5598] (collision-free, same tool0 pose). With it and `preferred_elbow_sign`/`preferred_wrist_sign` 1, six missions (USB-A yaw 0.6, 0, -2.2, 2.6; RJ45 1.2, -2.8) all passed at 17.7-23.0 rad per cycle, zero RRT detours, wrist 2 change 0.4-0.7 rad per stage (no flip), the horizontal turn a ~1.9 rad wrist-1 rotation in move_fixture, pre_insert/insert/retreat 0.1-1.4 rad. Applied to `bringup.yaml`, the local config, the motion default, the fake initial pose, `test_simulation_scene` and the docs.
- Checks: rebuild; all 8 offline suites and ROS `test_representative_path_sim` (demo x2, full mission complete), `test_simulation_planning`, `test_mock_mission`, `test_gripper_serial` pass. The real pendant home must be re-taught to the wrist-up joints (the first move from the old one turns the wrist over once). Not verified on hardware: plate centring, finger/camera offsets, camera-to-table clearance at insertion (sim: camera bottom about 11 mm above the table at the 80 mm port height).

### 2026-11-02 — Lab session: pendant home kept

- In the lab the user jogged the robot on the pendant toward the wrist-up home [90.63, -66.39, 73.71, 82.64, 90.30, -89.37] deg and got a protective stop (C157A0, collision detected by joint: Base). Payload/CoG on the pendant were not confirmed set. At the user's request, home reverted to the pendant home [1.5818, -1.6251, 1.8436, -1.7900, -1.5760, 1.5818] in `bringup.yaml`, the local config, the motion default, the fake initial pose, `test_simulation_scene` and the docs; `preferred_*_sign` back to 0, `horizontal_tool_wrist_sign` 1 kept. This matches the earlier 150 mm-plate sim run (all missions passed, with the wrist changing over in move_fixture/return_home via RRT detours).
- Also this session: the robot was first unreachable (no host on 192.168.0.x answered; the driver logged "Failed to connect ... 192.168.0.100:30004", so RViz showed a default pose). The VM now uses a passed-through USB-Ethernet adapter (`enx001cc2848013`, 192.168.0.77, 1 Gbit link) and the robot IP for this station was still to be read from the pendant. Both cameras enumerated but neither streamed even with raw `v4l2-ctl` (Broken pipe / no frames): VM USB passthrough, not the code.
- Checks: rebuild of motion/bringup/description; `test_simulation_scene`, `test_motion_description`, `test_real_bringup`, `test_bringup_config` passed. No real motion executed yet.
- Headless real-robot operation (user: everything from the terminal, nothing on the pendant): `headless_mode` setting (default false; real mode only) passed from `bringup.yaml`/CLI through `pickup.launch.py` to the UR driver; ignored local config sets it true. `scripts/cablebot.sh robot-status|robot-on|robot-off|robot-program|robot-unlock` call the driver's dashboard services and `/io_and_status_controller/resend_robot_program` (names and types checked against the installed ur_robot_driver 2.15.0). Diagnosis before this: ping and the dashboard connection worked (PolyScope 5.10.2), but no "reverse interface" connection, because no program was playing. Checks: bringup build, `bash -n`, `test_real_bringup` (new headless assertions), `test_bringup_config`, `test_cli_routing`, `test_motion_description` passed; local config evaluates to headless true. Not yet run against the robot.
- Terminal moves keep the gripper orientation: the user saw `scripts/cablebot.sh move` start to turn the gripper 180 deg (the CLI sent the fixed quaternion (1,0,0,0), while at home the TCP is about (0,1,0,0); the plan took 18.3 s at 3 %). `/motion/move` now treats an all-zero quaternion as "keep the TCP's current orientation", and `plan|move|linear` send zeros. README/PICKUP_TESTING updated. The same attempt also failed with "Failed to send trajectory ... ABORTED" because the driver log shows "Connection to reverse interface dropped" about 2.5 minutes earlier (the program was no longer running; `robot-program` resends it). Checks: motion rebuild, `bash -n`, `test_cli_routing` passed; real-robot TF at home read by the user, TCP [-0.148, 0.458, 0.249] tool-down, matches the model (flange z 0.402 - 0.153). Not yet re-run on the robot.
- Real-robot TCP height check (user, lab, 2026-11-02): commanded TCP to [0.40, 0.10, 0.04] via `move` + `linear` (keep orientation, 3 % speed); the measured finger-tip-to-table gap was 30-32 mm against 30 mm expected (TCP 10 mm above the tips). The gripper length in `gripper.yaml` (0.163 m flange to bottom) agrees within about 2 mm; no change made. This is the first commanded real motion with the current model.

### 2026-11-02 — First real demo run; far-side insertion and fixed pick orientation

- Real run (bag `recordings/gateway2_path`, 305 s): home, approach (wrist 3 about 2 rad, 21.7 s at 3 %), pick and lift executed on the UR5e; `move_to_pc` began a wrist flip (wrist 2 -1.57 toward -2.58) and the user stopped it ("twists in a way the real robot cannot"). The user also asked for a fixed gripper orientation until the pick.
- All-solution IK probe of the insertion pose for four approach yaws: robot side (0) is collision-free only with elbow up + wrist up or elbow down (a flip from the wrist-down pendant home); ±90 deg have no valid solution; far side (180 deg) is valid with elbow up + wrist down (the home posture).
- Changes: port frames yaw π (far-side insertion); `horizontal_tool_wrist_sign` 0; `cable_pick` yaw π (plug tip away from the robot = the gripper's home orientation); mission waypoint moves keep the TCP's exact current orientation; the grasp keeps the current orientation unless `use_detected_yaw` (new, default false); mission `tool_quaternion` (no-TF fallback) [0, 1, 0, 0]; the staging pose is `staging_clearance` (0.10 m) above the pre-insert pose instead of at waypoint 2 height (the latter made USB-A flip and spin: 78 rad).
- Sim results (domain 72): demo 18 rad, approach 1.3 rad; missions USB-A 21.7 rad (twice, identical), RJ45 19.6 rad; no stage with more than 2 rad of wrist motion, no RRT. All 8 offline suites and ROS `test_representative_path_sim`, `test_simulation_planning`, `test_mock_mission`, `test_gripper_serial` pass. Not verified on hardware: far-side clearance behind the box, plug keying in the reversed approach, reach margin (arm fairly extended at the far side).

### 2026-11-02 — Plate near-miss with the table during insertion; real plate geometry and 40 mm box riser

- Real demo (bag `recordings/gateway2_path1`): home → move_to_pc executed. The user e-stopped during `align` because the camera end of the flange plate approached the table. At the stop, `tool0` was 143 mm above the table with the tool horizontal. Photos showed the plate is not centred on the flange. Team measurements: flange centre → camera end 110 mm, → other end 40 mm, plate 90 mm wide, 5 mm thick (the model assumed 75/75 and 121). With the 80 mm box, the seated pose would have put the plate end about 0–12 mm above the table, or into it.
- `gripper.yaml`: `housing_collision` is the real plate footprint (y −0.110..+0.040, 90 mm wide) plus 10 mm padding on every side. Body, fingers and TCP moved so that the body is flush with the 40 mm end (team sketch; TCP y +0.0105 → −0.0245, `[MEASURE]`). `workcell.yaml`: the D435 sits under the plate's camera end (`camera_link` [0.0175, −0.0975, 0.030]). The port box is on a 40 mm riser: `pc_case` height 0.12, backplate z 0.12. At the seated pose the plate end is now about 52 mm above the table (about 17 mm if the grip point were at the old +0.0105).
- Checks: description/bringup rebuild; `test_motion_description`, `test_simulation_scene`, `test_real_bringup`, `test_bringup_config`, `test_pickup_units` passed; ROS `test_representative_path_sim` passed (demo twice, full 14-stage mission complete).
- Not verified: the grip-point position along the plate (the gripper was detached in the photos; the new TCP y moves the real pick point about 35 mm along the plug), the D435 position across the plate, and the physical riser. Re-run the TCP height check and measure the finger-pad centre before the next real pick.

### 2026-11-03 — Plate/riser model change reverted at the user's request

- The user ran the plate/riser model on the real robot and reported that the motion after the pick was wrong, then asked for the previous version back ("worked perfectly"; only the insertion depth was a problem). No bag of that run exists. `gripper.yaml` and `workcell.yaml` are restored to the 2026-11-02 far-side values: centred 150 mm plate box, TCP y +0.0105, `camera_link` [0, -0.0625, 0.078], port box 80 mm with no riser. In fake sim the plate/riser model used RRT fallbacks ("PTP blocked") during the mission; the cause was not isolated, and its real-robot motion was not measured.
- Checks: description/bringup rebuild; `test_motion_description`, `test_simulation_scene`, `test_real_bringup`, `test_bringup_config`, `test_pickup_units` passed; ROS `test_representative_path_sim` passed (demo twice, full mission complete, no RRT fallback in the log).
- Known hazard, NOT fixed: the restored model does not contain the measured plate overhang (110 mm from the flange centre to the camera end, 40 mm to the other end, 90 mm wide), so MoveIt cannot prevent this contact. Real plate-end height above the table with the 80 mm box, from the commanded tool0 height: demo `align` about 27 mm; mission `pre_insert` first move about 17 mm, then about -7 mm at `align_height`; seated about -22 mm. Mission `pre_insert`/`insert` must not run on the real robot until this is resolved. The sim pass does not show this because the model is wrong here.

### 2026-11-03 — Both cameras in RViz through Parallels camera sharing

- USB passthrough did not reach the VM: `rs-enumerate-devices` found no device and `lsusb` showed no Intel or Microsoft camera. Parallels camera sharing exposes each camera as a virtual webcam (`203a:fff9`), so librealsense cannot use the D435 and there is no depth. Added `scripts/pickup_shared_cameras.sh`: one terminal that finds both devices by name, publishes the D435 colour stream with `v4l2_camera` on `/camera/camera/color/image_raw`, runs the integrated pickup launch and stops the camera node when the launch ends. Motion, geometry and execution gates are unchanged; it stays plan-only unless `execute:=true scene_ready:=true` is added.
- Checks with the real shared cameras and the FAKE robot in isolated DDS domain 74, RViz off: D435 colour 28.1 Hz, webcam 27.6 Hz, `/joint_states` 499.9 Hz; SIGINT to the process group gave launcher exit 0 and no processes left. `bash -n` and `test_cli_routing` passed. The first test sent its signal to the wrong process and proved nothing about shutdown; its processes were stopped by domain and the test rerun.
- Not verified: the RViz panels, this script with the real robot, sustained streaming, and D435 depth (unavailable this way, so `cable_pose_estimator` and the recording preflight, which requires aligned depth, cannot use it).

### 2026-11-03 — Shared-camera launcher removed

- The user saw the shared D435 feed in RViz as a grey speckled image (the infrared sensor with its laser dots, so my "colour" label was wrong) and asked for the revert because depth is needed. Removed `scripts/pickup_shared_cameras.sh` and its `docs/PICKUP_TESTING.md` note. No other files changed. The integrated launch with `launch_d435:=true` is the camera route again; D435 depth needs real USB access (`8086:` in `lsusb`), which was not yet working in the VM at the time of this entry.

### 2026-11-03 — Real representative path recorded; final visualisation procedure

- Bag `recordings/gateway2_path3` (198.7 s, real run by the user, read back from the bag): home, approach, pick, grasp, lift, move_to_pc, align, retreat and return_home all report OK. `/tf_static` confirms the restored model (`gripper_tcp` y 0.0105, `camera_link` [0, -0.0625, 0.078]); targets are the cable at [0.25, 0.25] and the port at [0.475, 0.35], align z 0.148. No gripper was commanded (`use_gripper` false) and the held-connector attach reported "Configure measured payload dimensions/offset first", so this shows motion only, not a physical pick. A later `home` at 188.3 s reports FAIL ("Trajectory execution failed/stopped"); the cause is not in the bag and the arm's last sample was at the home pose.
- Checks this session: full seven-package build; `bash -n`; `test_cli_routing`, `test_real_bringup`, `test_bringup_config`, `test_motion_description`, `test_simulation_scene`, `test_pickup_units` passed; robot answered ping. No robot command was sent by the agent.
- Open: D435 depth still unavailable in the VM (`lsusb` shows `203a:fff9`, `rs-enumerate-devices` finds no device); RViz RGB-D display not shown with real depth. The plate overhang hazard in the previous entries still applies, so mission `pre_insert`/`insert` remain off limits on the real robot.

### 2026-11-03 — Real D435 with depth reached the VM

- The user reported `8086:0b07` in `lsusb`: the real D435 now reaches the VM at 5000M alongside the Parallels shared cameras (`203a:fff9`). `rs-enumerate-devices` lists it (serial 233722070464, firmware 5.17.0.10; driver reports USB 3.2). No code or config changed.
- Checks in isolated DDS domain 74, no robot and no RViz: `d435.launch.py` alone gave colour 23.2 Hz and aligned depth 29.0 Hz. Follow-up tests with the webcam (`pickup.launch.py` with `launch_robot:=false`, then D435 started 15 s before the webcam) gave webcam 29 Hz but no D435 topics. After the first run's shutdown the D435 re-enumerated (device 010 to 014): `lsusb` still lists `8086:0b07`, but its video nodes and `rs-enumerate-devices` did not recover ("No RealSense devices were found"). Both cameras together with depth are therefore NOT verified, and the cause is not established; those tests may themselves have left the device in this state.
- Not verified: RViz display, streaming during real robot motion, and whether the USB connection survives a VM restart.
- Follow-up (same day, D435 replugged by the user): webcam started first, D435 started 8 s later, isolated domain 74, no robot and no RViz: webcam 24.5-27.1 Hz, colour 24.2 Hz, aligned depth 26.1-29.0 Hz, all at once for about 30 s. On stopping, the kernel logged a D435 USB reset and reconnect followed by `uvcvideo ... Failed to initialize the device (-5)`, and `rs-enumerate-devices` then found no device, so a replug is needed after each D435 stop. Not verified: RViz display, streaming during real robot motion, runs longer than about 30 s.

### 2026-11-03 — Cameras and motion confirmed by the user

- The user ran the webcam-first, D435-second procedure on the lab setup and reported "everything is perfect now". This is the user's report; the agent did not observe the run, and no bag from it was inspected. No code changed. Still applies: replug the D435 after each stop; mission `pre_insert`/`insert` stay off limits on the real robot (plate overhang not in the model); the demo shows motion only (no gripper actuation, no physical pick or insertion).

### 2026-11-03 — Demo pick height: change tried and reverted

- The user measured the real finger tips 7-9 mm above the table at the demo pick (TCP z 0.020, model gap 10 mm). Bag `recordings/gateway2_path3` shows the TCP at z 0.0201 with 0.01 deg tilt at pick. `cable_pick` z was set to 0.015, then restored to 0.020 at the user's request; they will change it later. With 0.015, `test_motion_description`, `test_simulation_scene` and `test_real_bringup` passed and all nine demo stages passed in `test_representative_path_sim`, but that script then exited with an AssertionError (`[ros2run]: Process exited with failure 1`). The cause was not established because the rerun was stopped, so 0.015 is not verified.

### 2026-11-04 — D435-only mission, new home, 120 mm box, checked straight lines

- User list: new home (FK flange [0.377, 0.128, 0.832] matches their pose within about 1 mm), webcam removed everywhere, scan/pick/waypoint 2/check ports/insert/recede/home flow, box top 120 mm, gripper +3 mm (TCP z 0.156, middle of their 2-4 mm), live perception in RViz, motion sensible at any orientation. New `scene_detection.py`, `synthetic_scene.py`, `sim_d435`, `scripts/cablebot.sh sim-mission`, `BoxDetection`; measured plate in `gripper.yaml` (`housing_collision` y -0.110..+0.040 + margin).
- First 12-orientation run all "completed" but with up to 111.5 rad per cycle, and a rerun of one case drove the simulated TCP to z -0.706 m during a 10 mm insert (then timed out). Causes found by logging plans: a collision on the straight line makes collision-aware IK restart from random seeds, so `computeCartesianPath` returned far-branch paths; the old 0.3 rad per step limit let them through; the start of a descent was solved separately from its end, so the two could be on different branches; the check stopped short of the align height; IK allowed over-the-back shoulder solutions. A wrist flip at the old 0.25 m waypoint was the upper arm avoiding `sideWall` (probed with `/check_state_validity`).
- Motion: every Cartesian path must stay within 2 mm of its line, within `cartesian_max_joint_rate` 15 rad/m per step and overall, or nothing executes. `follow_up` moves walk the line back from its end, test the line (collision-checked to its end, continuity plus `line_check_extension` 0.05 m and `line_singularity_margin` 0.15 past it), reject over-the-back poses, and fail instead of using an unchecked pose goal. Mission: `waypoint_height` 0.18, `pregrasp_height` removed, follow-up to align height, 12 moves per cycle.
- Result, 12 orientations (fake robot, rendered D435, `velocity_scale` 0.5): all complete. Ten cycles 17.2-30.4 rad with no RRT; two outliers, 42.6 rad (wrist flips in `move_cable`/`move_fixture`) and 58.6 rad (2 RRT; `move_fixture` 17.7 rad, `return_home` 19.1 rad). Worst stage over all cases: approach 1.34, lift 1.33, pre_insert 0.93, insert 0.11, retreat 1.04 rad; plate at least 52 mm above the table in the descent cases. Plug direction detected within about 1 deg. No rerun after the last doc-only edits.
- Checks after the final code: full build; `test_scene_perception`, `test_pickup_units`, `test_cli_routing`, `test_bringup_config`, `test_motion_description`, `test_simulation_scene`, `test_real_bringup`, gripper transport/firmware policy; ROS `test_gripper_serial`, `test_simulation_planning`, `test_mock_mission` (count updated to 12 moves per cycle), `test_representative_path_sim`; `bash -n`; `git diff --check`. All passed. Tests need `source scripts/env.sh` first, despite the note about offline tests.
- Local config: perception, gripper (serial, `gripper_interface: control`) and mission on. `execute`, `scene_ready`, `pickup_orientation_calibrated`, `payload_geometry_configured` left false: those are assertions for the operator after measuring. `pickup.launch.py --print` with it evaluates; not started against the robot.
- Not verified: anything on the real robot or real D435 in this flow, RViz window, real grip or insertion. To measure: TCP y -0.0245, `plug_tip_offset`, camera extrinsic, plug dimensions. `default_connector_type: usb_a` is an assumption. Keyed plug heading (USB tongue, RJ45 latch) is not detected. `sideWall` and the other walls are reference values that now shape the motion; check them against the bench. RRT outliers are not repeatable by nature.

### 2026-11-04 — One-command mission: `sim-run` and `real-run`

- `scripts/run_mission.sh` behind `scripts/cablebot.sh sim-run` (fake robot, rendered D435, no prompts) and `real-run` (config/local/bringup.yaml, default `velocity_scale` 0.1). Both wait for a plan-only home to succeed, so motion, robot state and collision scene are up, then run the stages; launch output goes to `log/`. `real-run` refuses unless `pickup_orientation_calibrated` and `payload_geometry_configured` are true in the config and the D435 and Teensy are present, waits for the robot program, asks for `RUN` before going home and again after printing the scan. Ctrl-C calls `/motion/stop` and `/mission/stop` first. The script never sets the two operator settings itself.
- Checks: see the results reported with this change; `real-run` was run only with `robot_mode:=fake`, the rendered camera and a temporary config. Never run against the real robot.


### 2026-11-10 — Integrate FSR end effector into revised staging mission

- Ported the relevant implementation from `ros2/end_effector` (`5329fa1`): FSR/angle firmware, explicit serial sensor selection, contact interfaces, host checks, bench/calibration utilities and gripper tests. Preserved staging's disabled firmware actuation, unset contact threshold, disabled host commands and all execution/calibration/payload/scene gates. Shared YAML requires calibrated contact when CLOSE is enabled; action mode remains the default for existing simulations.
- Adapted only the gripper-related mission behaviour: control mode requires fresh valid FSR telemetry, rejects missing/unchecked CLOSE contact before payload attachment, checks health during gripper-dependent observations/motion, and sends gripper STOP alongside motion STOP on errors/cancel. Reset waits for pending stop requests, rearms the gripper and requires new healthy telemetry. FSR jaw contact is explicitly not cable retention. Sequence, pose generation, motion planner, description, perception and robot launch remain unchanged.
- Build initially failed on stale generated webcam links from an older checkout. Preserved generated bringup build under `/tmp/cablebot-fsr-build-backup-js0_7p9h`, rebuilt all seven packages successfully. Early checks run before that rebuild finished reported missing bringup imports; rerunning after completion passed. ROS tests run outside the sandbox for DDS/log access.
- Passed pickup units (2), CLI routing (11), bringup configuration (4), motion description (13), simulation scene (4), real/fake/capture launch construction (4), rendered-scene perception (13), serial transport (4), native firmware policy (1), bench-tool PTY tests (3), serial ROS PTY tests (3), six FSR-mission integration tests (all 16 stages; missing/unchecked/invalid contact, stale telemetry before/during motion, stop/action cancel during CLOSE and reset/rearm), and the existing mock mission regression. Fake MoveIt planning/collision checks and default execution/missing-scene gates also passed. The representative-path regression passed twice consecutively and its full 16-stage mission then completed on fake hardware with the rendered D435 and mock action gripper. The separate FSR mission tests use synthetic motion; no physical validation is implied. Python parsing, all shell syntax and whitespace checks passed.
- Initial FSR test failures were over-specific expected error text: the host can report its fault before the command response is consumed, and its watchdog publishes stale-telemetry faults before the mission's own timeout. Added the host detail to mission fault messages and asserted the actual no-attachment/stop behaviour; rerun passed.
- No physical camera, robot or Teensy was used. Teensy toolchain is unavailable in this environment, so the sketch was not compiled or flashed here. Measured jaw angles, FSR threshold/force calibration, retained grip after PWM detach, real paths and real pickup/insertion remain unverified. Insertion is still position-only, with no seating verification.


### 2026-11-10 — Refresh system diagram after FSR integration

- Used the `ros2/end_effector` seven-package diagram as the layout/style reference, replacing staging's old proposal. Corrected the reference's stale webcam/waypoint, eight-stage mission, unimplemented-port and INA219 labels. Shows current D435/base-frame cable, box and port observations; all 16 stages and repeat; motion/named, payload and insertion-contact endpoints; a separate direct MoveIt scene update; FSR service/contact/telemetry/STOP/REARM alongside the default mock/measured-width action; Teensy calibration gates and unverified physical retention/insertion.
- Retained purple package containers, green circular nodes, yellow interfaces and blue upstream boundaries; hardware is peach. Refreshed `system_architecture.drawio.png` and `system_architecture.png` with matching embedded editable XML.
- Replaced the obsolete Windows-font architecture builder with a system-Python/Pillow renderer of the authoritative draw.io file. Added `--check` for IDs/references, parent/page bounds, node circles and PNG/XML/preview consistency. Generation also checks text width/height. Updated README's stale not-runnable status and testing-guide regeneration commands.
- Checked labels and directions against current package manifests, interfaces, mission, perception, gripper, motion, recording and launch sources. Passed rendering/text-fit checks, XML/embedded metadata and preview equality checks, seven-package/node-parent/interface/stage inventory, Python parsing, repeatable regeneration and `git diff --check`. Visually inspected the rendered layout. No ROS nodes, camera, Teensy, real robot or motion tests were run for this documentation/diagram change; earlier runtime evidence remains as recorded above.
