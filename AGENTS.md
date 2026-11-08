# Cablebot repository guidance and progress

Last reviewed: 2026-11-09. This file applies to the whole repository.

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
Perception contains a D435 RGB-D node and retained legacy webcam waypoint node; webcam acquisition and its node are disabled by default. Node names,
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
| Observation recording | `capture.launch.py`, `scripts/record_session.sh` | D435-only camera preflight and recording, no webcam topics; configured fake/real robot mode with execution disabled. Synthetic status/static-TF bag check and short physical LifeCam/D435 colour/aligned-depth recording passed; sustained acquisition and calibrated perception remain unverified. |
| Architecture diagram | `system_architecture.drawio`, matching `.drawio.png` | Seven packages with aligned camera/topic rows, consistent typography, circular node symbols, implemented interfaces and upstream/hardware boundaries; disabled legacy webcam and missing D435 staging publisher, planned D435 port identification, runtime sensor selection, angle commands, reference-firmware mission grip gap and temporary telemetry-off bench setting explicitly marked. Gripper INA219/telemetry-off annotations predate the FSR migration; current wiring/protocol is in the firmware guide. XML/embedded preview consistency and visual layout previously checked; not runtime/hardware validation. |
| Mock backend | `src/cablebot_bringup/` | Synthetic observations and motion endpoints for isolated mission debugging. |
| Webcam (legacy, disabled by default) | `src/cablebot_perception/`, upstream `v4l2_camera` | Integrated and standalone acquisition now use V4L2; independent webcam node handles marker/black-shape scene localisation and calibrated staging waypoints. Legacy standalone `device` argument is translated. Physical acquisition was not rerun for the refactor. |
| RGB-D pickup perception | `src/cablebot_perception/` | Marker-based USB-A/RJ45 classification and depth deprojection; optional full-image cable-shape depth observation reports unknown type and is rejected by the mission. Visual port detection remains unimplemented. |
| Camera calibration | `scripts/calibrate_webcam.py` | Interactive four-point table calibration helper. Measured deployment calibration still required. |
| MoveIt motion | `src/cablebot_motion/src/motion_controller.cpp` | Independent motion endpoint, planning/execution controls, stop/rearm and held-object geometry support. Real paths and scene require validation. |
| Gripper host | `src/cablebot_gripper/` | FSR/open-loop serial negotiation (`use_fsr`), raw ADC/voltage telemetry and optional required sustained-force-contact CLOSE (`require_force_contact`); OPEN/CLOSE/HOME, STOP/REARM and watchdog preserved. Updated PTY host regression passed. Measured-width mission action remains separate and unsupported by reference MCU; hardware unverified. |
| Gripper FSR bench testing | `firmware/test_gripper.py` | Direct serial sensor-only, servo-only and combined tests with explicit motion/rearm, live readings, optional CSV and STOP cleanup. `calibrate_gripper.py` aliases the new tool; INA219 report workflow retired. PTY mode/failure checks passed; mounted-FSR threshold and physical retention unverified. |
| Teensy firmware | `firmware/teensy_gripper/` | Teensy 4.1 pin-6 servo and A0 FSR/10k divider, 12-bit averaged ADC, saturation fault, bounded angle commands, optional calibrated sustained CLOSE contact and STOP/REARM. INA219/current protection removed. Telemetry enabled; automatic startup HOME disabled. Nominal SF3218MG mapping retained. Full Teensy 4.1 compilation and native policy checks passed; flashing, mechanical calibration and physical contact/holding unverified. |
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

- Flash the compiled Teensy servo/FSR reference, validate divider/mounted-jaw readings and calibrate the ADC contact threshold and mechanical travel. Validate physical holding and measured jaw/grip feedback before mission integration; INA219 electrical protection is no longer present.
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


### 2026-11-02 — Gripper audit and explicit open-loop servo option

- Traced mission measured-width MOVE/action requests, host OPEN/CLOSE/HOME services and repository Teensy sketch. High-level JSON commands/replies match; the sketch rejects MOVE and supplies no measured jaw width or retained-object evidence. INA219 measures electrical load and enforces limits, not cable detection. Mission grip checks remain intact.
- Added firmware `USE_INA219=false` option: skips I2C setup/sampling and electrical readiness checks, retains actuation/pulse/duration validation, STOP/REARM, disconnect and malformed-input stops. Continues explicit OPEN LOOP telemetry with invalid/null electrical readings and fault/command detail; no synthetic grip evidence.
- Added calibrated servo angle endpoints, safe min/max gripper angles, OPEN/CLOSE targets and explicit 90-degree HOME reference. Pulse endpoints remain unset and actuation disabled by default. Boot does not home/move; HOME commands the assumed half-open reference. Updated firmware guide and pickup instructions, including using the breakout's existing shunt and requiring firmware rebuild/upload for these settings.
- Passed native C++ policy harness (sensor bypass/readiness, bounds, angle conversion and existing electrical/rollover cases), three serial transport tests and expanded ROS PTY integration covering open-loop null telemetry/CLOSE plus existing measured-action regression, timeout/STOP/cancel/stale telemetry. Initial sandbox run emitted DDS socket restrictions; rerun outside sandbox passed. Whitespace check passed.
- No ttyACM/ttyUSB/by-id serial device was visible and arduino-cli was unavailable. Loaded Teensy firmware identity, whole-sketch Teensy compilation/upload, exact breakout resistance/rating, servo calibration, physical communication/holding and end-to-end real pickup remain unverified. Completed timed commands still detach PWM, so continuous holding is not guaranteed.


### 2026-11-02 — ROS-supplied servo targets and 90-degree startup reference

- OPEN/CLOSE now require numeric serial `angle_deg`; the ROS host sends its `open_angle_deg` / `close_angle_deg` parameters on every service request. Added central YAML settings (180.0/0.0 provisional defaults). Targets can change through ROS parameters without reflashing; Teensy enforces its compiled travel/pulse and electrical/stop checks. Old angle-free OPEN/CLOSE requests are rejected, requiring host and firmware updates together.
- HOME omits angle and commands the fixed 90-degree reference. Added `HOME_ON_STARTUP=true`: one-time 90-degree command after USB connection with valid configuration, explicit firmware actuation enable and healthy enabled sensor. STOP cancels pending startup homing; accepted explicit servo commands supersede it. Startup is independent of the ROS command-enabled gate and uses unsolicited ID 0 completion. Timed commands still detach PWM and do not establish measured homing/holding/grip.
- Updated firmware/pickup guides for serial payloads, ROS parameter configuration and startup behaviour. Retained prior uncommitted open-loop changes.
- Passed native policy harness including finite/travel checks and pulse conversion, three transport tests, ROS PTY regression asserting nondefault OPEN=145/CLOSE=35 payloads and angle-free HOME, three bringup configuration tests, Python compilation and whitespace checks. ROS serial rerun outside sandbox passed after DDS restriction messages; config rerun outside sandbox passed after read-only log-directory failure.
- No full Teensy compilation, upload, startup motion or physical gripper test performed. Pulse calibration remains unset and ACTUATION_ENABLED remains false by default. Mission measured-width/grip feedback requirements remain unchanged.


### 2026-11-02 — INA219 current calibration tool

- Added `firmware/calibrate_gripper.py` using system Python and the existing ROS-independent serial transport. Records idle/open/free-close/cable-grip CSV/JSON trials, current mean/p95/peak, load-side voltage minimum and active sample counts. No ROS installation or pyserial required; tool runs within this repository.
- Idle is passive; motion requires explicit matching command and target angle. Explicit per-trial `--rearm` supports clearing an inspected stop latch; no implicit reset, pulse sweep, limit changes or firmware write occurs. Valid, shunt-verified sensor telemetry is required; faults/staleness abort, and commanded trials send STOP on completion/error/Ctrl-C. Failed-trial evidence is preserved and existing output directories rejected. Firmware startup homing must be disabled separately for calibration.
- Report deduplicates trial paths, excludes failed/short/no-active-motion evidence, requires repeated trials for all four labels, and only emits an overcurrent candidate when observed peak plus user-supplied margin is below a user-supplied component ceiling. No contact/grip threshold is inferred; 100 ms reporting can miss 50 ms MCU protection samples and faster transients.
- Added `firmware/CURRENT_CALIBRATION.md` and firmware/pickup guide links with bench preparation, existing-limit bootstrap constraint, trial/rearm commands, 5 V load-drop considerations and evidence limitations. Existing firmware actuation and electrical defaults remain unchanged.
- Passed four hardware-free calibration tests using PTY telemetry and report fixtures: passive recording, target/rearm/completion/STOP protocol, fault/stale abort with saved evidence, repeated-trial/headroom/duplicate-path reporting and invalid-measurement exclusion. Python compilation, CLI help and whitespace checks passed. No serial hardware, actual INA219 calibration, servo motion, cutoff validation or Teensy compilation/upload performed.


### 2026-11-02 — Opt-in sustained-current CLOSE contact detector

- Added disabled-by-default MCU `CURRENT_CONTACT_ENABLED`, calibrated `CONTACT_CURRENT_A`, startup ignore and sustained-current dwell. CLOSE checks healthy samples, rejects invalid sensor/threshold/timing settings, ignores startup surge and requires continuous high readings with bounded gaps. Electrical faults and USB disconnect retain priority and clear contact; overcurrent cannot count as contact. Contact ends the command and detaches PWM; no-contact timeout returns failed completion. This is electrical contact (cable/jam/end stop unresolved), never measured cable retention.
- Added `contact_checked`/`current_contact_detected` to GripperControl responses and GripperTelemetry, plus telemetry CLOSE command ID. OPEN/HOME/STOP/REARM/fault clear history; host stale messages default to no contact. ROS `require_current_contact` optionally adds a strict CLOSE request and rejects missing/legacy/malformed evidence. Existing measured-width action and mission object-contact/scene/execution checks remain unchanged; no contact heuristic is promoted to verified grip.
- Extended calibration CSV with contact evidence fields; documented collecting baselines with detector disabled, selecting a separate contact threshold below overcurrent protection, compiling/flashing, strict bench use and limitations. Feature/strict-host settings remain false and threshold remains unset; no guessed current threshold or continuous-hold policy added.
- Built cablebot_interfaces, cablebot_gripper and cablebot_bringup successfully under Humble. Passed native policy harness (config bounds, startup/normal-load/spike/dwell/gap/invalid/fault/rollover cases), three serial transport tests, four calibration tests, expanded ROS PTY integration (contact flags/IDs, strict requests and missing/legacy/malformed rejection plus previous serial regressions), mock mission integration and three central configuration tests. ROS tests ran separately outside sandbox for DDS/log access. Python compilation and whitespace checks passed.
- Arduino/Teensy toolchain remains unavailable: no whole-sketch MCU compilation/upload or hardware validation. Actual threshold separation, time windows, physical PWM-detach behaviour and retained-cable holding remain unverified. Current alone does not support safe autonomous lift/carry; measured feedback and validated holding policy remain outstanding.


### 2026-11-02 — ROS-selected runtime INA219 mode

- Replaced compile-time USE_INA219 with `SET_SENSOR_MODE` serial selection. Firmware boots without a selected mode or I2C access, rejects switching while active, clears measurement/contact state and disarms on selection, and requires explicit REARM before motion. Existing faults are preserved. Enabled-mode init/read failure faults rather than falling back; disabled mode skips I2C and contact detection whether the breakout is present or absent. USB disconnect clears selection/arming. Optional 90-degree startup HOME now waits for selection and explicit rearm.
- Added default-true, restart-only/read-only ROS `use_ina219` parameter and central YAML setting. Host requires completed matching selection acknowledgement, cleans up failed startup, refuses disabled-sensor/required-contact combinations and gates commands on matching fresh selected-mode telemetry. Added selected/enabled fields to GripperTelemetry and explicit rcl_interfaces dependency for parameter descriptors. Shared serial mode helper rejects legacy, mismatched and failed acknowledgements.
- Calibration tool explicitly selects INA219 mode before recordings, verifies post-selection telemetry and retains explicit motion/rearm behaviour; idle configuration does not command movement. Updated firmware, calibration and pickup guides for one-time protocol flash, runtime selection, absent-breakout operation and rearm/startup-home implications.
- Built cablebot_interfaces, cablebot_gripper and cablebot_bringup under Humble. Passed native policy harness including unselected/active-switch/disarm/rearm/disconnect transitions; four transport tests including both modes and missing/opposite/failed acknowledgements; four calibration tests; three ROS serial tests including sensor-enabled and sensor-absent synthetic modes, mode mismatch rejection, read-only parameter enforcement and incompatible config rejection. Python compilation and whitespace checks passed. Mock mission integration and three central configuration tests also passed after the change; ROS regressions ran outside sandbox for DDS/log access.
- Firmware still requires calibrated pulse/travel, enabled actuation and (for sensor mode) verified shunt/electrical limits; contact configuration remains firmware-owned and disabled/unset by default. No full Teensy compilation/upload, physical unplug/replug or sensor/servo testing performed. Synthetic no-sensor tests establish host/protocol behaviour, not electrical/hardware validation.


### 2026-11-03 — ArduinoJson status-name ambiguity fix

- Renamed the sketch global `detail` to `statusDetail` to avoid the reported compiler ambiguity with library namespaces. Preserved the serial JSON `detail` key and all motion/configuration gates.
- Passed native firmware policy checks and `git diff --check`. Full Teensy compilation/upload and physical operation were not performed; the toolchain remains unavailable locally.


### 2026-11-03 — SunFounder nominal servo mapping for bench setup

- Set nominal SF3218MG pulse endpoints to 500/2500 microseconds and servo range to 0–270 degrees based on the user-identified SunFounder 20 kg servo. Exact label identity and measured mapping remain unverified. Preserved user-enabled actuation, startup HOME at 90 degrees and existing 0–180-degree mechanism command limits; no electrical/stop checks changed.
- Updated pickup guide with sensor-absent Serial Monitor selection/rearm and startup behaviour. Native firmware policy test and whitespace checks passed. No full sketch compilation, upload or physical movement performed by the agent.


### 2026-11-03 — Temporary quiet Serial Monitor mode

- Added firmware TELEMETRY_ENABLED=false to suppress periodic output at user request. Command replies and internal sampling/protection remain enabled; ROS watchdog/recording requires restoring true and reflashing. Updated pickup instructions.
- Native firmware policy test and git diff --check passed. No full Teensy compilation/upload or hardware test performed.


### 2026-11-03 — Audit architecture against current source

- Compared the diagram with seven package manifests, mission sequence/endpoints, perception publishers, robot launch/controller selection, gripper host interfaces and current Teensy configuration/command handling. Existing package layout and mission/motion flow remain valid.
- Updated editable draw.io labels and matching PNG for ROS-supplied angles, sensor/open-loop selection and REARM, optional electrical CLOSE contact, fixed startup HOME, timed PWM detach and STOP power limitation. Explicitly marked the reference firmware's unsupported measured-width mission action and the current telemetry-disabled bench setting that blocks ROS motion commands until restored. Preserved circular-node styling and existing connections.
- Passed XML parsing, seven-package inventory, parent/edge-reference, circular-node and embedded PNG/XML equality checks. Visually inspected the updated PNG; git diff --check passed. Documentation/diagram changes only; no ROS nodes, MCU compilation/upload or hardware validation performed.


### 2026-11-03 — Architecture diagram layout cleanup

- Aligned camera cards and observation topic cards with their node rows, straightened camera input arrows, standardised typography and spacing, and shortened dense descriptions. Preserved seven-package ownership, circular-node colour conventions, interfaces and explicit hardware/mission limitations. Updated both editable draw.io and its PNG with matching embedded XML.
- Passed XML/reference, circular geometry, text-fit and embedded XML equality checks; visually inspected the rendered preview. git diff --check passed. Diagram/documentation only; no runtime or hardware checks required or performed.


### 2026-11-03 — Diagram text and arrow clearance

- Reduced the small bringup-node labels to fit inside their circles and rerouted the motion-service connector above the motion package heading, eliminating its heading intersection. Updated draw.io and matching embedded-editable PNG.
- Checked actual rendered text bounds against every other text block, rectangular/circular containment and every arrow segment with clearance margins; zero collisions remain. XML/edge-reference and PNG/XML equality checks and git diff --check passed. Visually inspected the final PNG. Diagram-only change; no runtime or hardware validation.


### 2026-11-03 — Bringup title clearance correction

- Enlarged the bringup package container and moved both circles and supporting cards below a dedicated title band, retaining space above the next package row. Updated editable XML and embedded PNG together.
- Passed child containment, minimum header offset, rendered text/arrow collision and embedded XML consistency checks; visually checked the bringup crop. git diff --check passed. No runtime changes.


### 2026-11-03 — D435-only operation and recording

- Disabled webcam acquisition by default in pickup/central config and local config. Perception now starts the legacy port_locator only when launch_webcam is explicitly enabled; D435 perception remains independent. Removed the webcam RViz display and generator entry. Legacy source/CLI remains available for compatibility; no replacement staging observations were fabricated.
- Recorder no longer selects any webcam topics or requires webcam images; preflight requires D435 colour and aligned depth only. Removed webcam recording QoS entries. Updated README, testing guide and editable architecture/PNG to mark webcam disabled and D435 staging/fixture waypoint generation unimplemented. Existing mission still requires fresh workspace waypoints and cannot progress in physical D435-only operation without a valid replacement publisher; mission motion/grip gates remain unchanged.
- Passed three bringup configuration tests including inactive default webcam perception, eight CLI dispatch tests, synthetic D435-only preflight success/missing-depth rejection, Python compilation, recording shell syntax, diagram text/arrow/containment/XML consistency checks and git diff --check. Rebuilt cablebot_bringup successfully under Humble. No live D435, rosbag capture, RViz GUI or robot/Teensy hardware tests performed.


### 2026-11-09 — Replace INA219 with A0 FSR and independent bench tests

- Replaced INA219 I2C acquisition/electrical limits with a bare two-wire FSR divider: 3.3V → FSR → A0 (Teensy 4.1 pin 14), 10 kΩ from A0 to GND. Explicit 12-bit ADC/eight-sample averaging reports raw counts and nominal voltage, never guessed kg/N. Saturation faults before contact; zero remains valid unloaded and cannot diagnose an unplugged sensor/ground short. No current/voltage or calibrated maximum-force protection remains.
- Migrated firmware/host handshake to use_fsr/fsr_enabled, ROS strict CLOSE to require_force_contact and interface contact results to force_contact_detected. Kept explicit open-loop mode, bounded commands, angle limits, STOP/REARM, contact dwell/gap checks, no-contact failure and mission execution/calibration/scene gates. Default detector disabled and CONTACT_THRESHOLD_ADC=0 require measured calibration. PWM detaches on completion/contact; retention is not inferred. Measured-width MOVE remains explicitly unsupported by reference firmware.
- Enabled periodic telemetry and disabled automatic startup HOME for passive sensor testing. Added firmware/test_gripper.py with sensor/servo/both modes, explicit motion/rearm, optional CSV, mode/freshness/validity checks and STOP cleanup. Passive readings can inspect an existing STOP latch without clearing it. Replaced obsolete current calibration entrypoint with a bench-tool alias and retired its report guide. Updated shared config, README, pickup and firmware/config guides; removed old active current fields from code/tests. Existing diagram assets were preserved; their older gripper annotations are explicitly flagged as superseded by the FSR guide.
- Full seven-package Humble build passed. Full sketch compile for teensy:avr:teensy41 passed with the installed Arduino CLI/Teensy toolchain (output in /tmp/cablebot-fsr-teensy-build); no upload performed. Native policy test, four transport tests, three bench PTY tests (separate/combined modes, explicit-motion validation, stale/invalid/timeout/missing-contact STOP paths), three ROS serial PTY tests, mock mission integration, three bringup configuration tests, eight CLI tests and ten algorithm/state tests passed. ROS graph/config tests reran outside the sandbox for DDS sockets/default log directory access. Python/shell syntax and git diff --check passed.
- No physical serial device, FSR, servo, cameras or robot were accessed. Flashing, ADC baselines/contact threshold, safe force and travel, PWM-detach behaviour and retained grip remain unverified. Nominal servo mapping is not measured calibration. Old local sensor parameters must migrate; rebuild/restart all interface consumers.
