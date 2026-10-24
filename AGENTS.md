# Cablebot repository guidance and progress

Last reviewed: 2026-10-24. This file applies to the whole repository.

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
Perception contains independent webcam waypoint and D435 RGB-D nodes. Node names,
topics and YAML sections remain unchanged. Acquisition uses upstream V4L2 and
RealSense. Removed camera/UI/static-TF/verification/empty-config scaffolds and
unfinished full manipulation controller must not be treated as implemented.
The editable `system_architecture.drawio` and matching PNG show the current architecture;
`docs/ORIGINAL_DESIGN.md` remains a historical proposal.

## Current implemented scope

The current mission picks up one labelled connector from a stationary table and
carries it to a fixture staging waypoint. Its eight steps, defined in
`src/cablebot_mission/cablebot_mission/sequence.py`, are:

`observe_workspace -> move_cable -> observe_depth -> open_gripper -> approach -> close_gripper -> lift -> move_fixture`

Completion means the cable is held at fixture staging. Insertion, release,
return home and repeated cable handling are not implemented in this sequence.

## Implementation status

| Area | Source | Current state |
| --- | --- | --- |
| Mission sequencing | `src/cablebot_mission/` | Eight-stage pickup/transfer sequence, manual stepping and task action; failed stages require reset. Physical operation remains unverified. |
| Observation recording | `capture.launch.py`, `scripts/record_session.sh` | Camera/perception/mission capture with configured fake/real robot mode, execution disabled and SQLite rosbag topic selection. Synthetic status/static-TF bag check and short physical LifeCam/D435 colour/aligned-depth recording passed; sustained acquisition and calibrated perception remain unverified. |
| Architecture diagram | `system_architecture.drawio`, matching `.drawio.png` | Seven packages with circular node symbols, implemented interfaces and upstream/hardware boundaries; planned D435 port identification explicitly marked. XML/embedded preview consistency and visual layout checked; not runtime/hardware validation. |
| Mock backend | `src/cablebot_bringup/` | Synthetic observations and motion endpoints for isolated mission debugging. |
| Webcam | `src/cablebot_perception/`, upstream `v4l2_camera` | Integrated and standalone acquisition now use V4L2; independent webcam node handles marker/black-shape scene localisation and calibrated staging waypoints. Legacy standalone `device` argument is translated. Physical acquisition was not rerun for the refactor. |
| RGB-D pickup perception | `src/cablebot_perception/` | Marker-based USB-A/RJ45 classification and depth deprojection; optional full-image cable-shape depth observation reports unknown type and is rejected by the mission. Visual port detection remains unimplemented. |
| Camera calibration | `scripts/calibrate_webcam.py` | Interactive four-point table calibration helper. Measured deployment calibration still required. |
| MoveIt motion | `src/cablebot_motion/src/motion_controller.cpp` | Independent motion endpoint, planning/execution controls, stop/rearm and held-object geometry support. Real paths and scene require validation. |
| Gripper host | `src/cablebot_gripper/` | Existing measured-width action plus gated OPEN/CLOSE/HOME service, STOP/REARM and independent INA219 telemetry reader/watchdog. PTY checks passed for high-level commands, interleaved/idle telemetry, action regression, timeout/cancel and stale telemetry; physical USB/hardware unverified. |
| Teensy firmware | `firmware/teensy_gripper/` | Arduino reference for pin-6 servo and INA219 on SDA18/SCL19: bounded OPEN/CLOSE/HOME commands, STOP/REARM, electrical limits and telemetry. Actuation disabled pending verified pulses/shunt/limits. Native policy checks passed; full Teensy compilation and physical operation unverified. No measured jaw/grip feedback. |
| UR5e simulation | `src/cablebot_bringup/launch/pickup.launch.py`, `robot_sim.launch.py`, `scripts/cablebot.sh sim` / `pickup` | Modular mission/camera/perception/gripper bringup with fake-default UR5e and explicit real mode requiring IP/calibration, shared MoveIt models and camera-enabled RViz. Real-mode launch construction passed; physical connection remains unverified. Headless MoveIt planning and default execution rejection passed; RViz launch-argument isolation checked. Camera capture, GUI rendering and trajectory execution remain unverified. |
| Robot/deployment configuration | `src/cablebot_description/`, `src/cablebot_bringup/config/` | Populated fake-mode reference table/Xacro with camera-free default visual and four safety boxes; optional uncalibrated tool stub. Shared driver/MoveIt/RViz model, folded fake startup and required-scene-object checks. Real mode excludes/rejects reference scene/stub. Measured deployment TCP/registration/geometry remain required. |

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

- Configure and compile the Teensy servo/INA219 reference for the exact servo and shunt; validate electrical limits, physical behaviour and measured jaw/grip feedback before mission integration.
- Measure camera extrinsics, table calibration, fixture registration and gripper TCP; validate pickup orientation.
- Provide deployment robot/fixture geometry and validate collision scenes and controller selection.
- Exercise Humble fake-hardware simulation, MoveIt trajectory execution and both real camera streams end to end.
- Validate real pickup and transfer incrementally using the testing guide.
- Implement insertion/contact monitoring and seating verification before extending mission completion beyond staging.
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
