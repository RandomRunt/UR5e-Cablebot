# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

@AGENTS.md

`AGENTS.md` (imported above) is the authoritative working agreement, implementation-status table and
progress log. Follow its rules: Humble/22.04 only, keep mock results distinct from hardware validation,
preserve plan-only and safety gates, and after meaningful work update the status table and append a dated
progress entry that records the checks you actually ran. Read `docs/PICKUP_TESTING.md` before
implementation and `docs/MOTION_PLANNING.md` before motion/description changes.

## Commands

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install            # all seven packages
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select cablebot_bringup
source scripts/env.sh                                         # refuses non-22.04 / non-Humble shells
```

Tests are plain `unittest` scripts under `tests/` (no pytest/colcon test). Run one file with
`/usr/bin/python3 tests/<file>.py`. Run a single case with
`/usr/bin/python3 -m unittest tests.test_pickup_units.PickupUnits.test_sequence_full_cycle_and_repeat`
from the repo root. Offline tests insert `src/<package>` into `sys.path`, so they do not need a build.
ROS-graph tests (`test_mock_mission`, `test_gripper_serial`, `test_simulation_planning`,
`test_representative_path_sim`) need a built and sourced workspace. Each one picks its own DDS domain, so
run them one at a time. They may need to run outside a sandbox for DDS sockets.

`scripts/cablebot.sh <cmd>` is the operator CLI (it sources `env.sh`). Key subcommands: `sim` (fake UR5e +
scene + RViz, no devices), `sim-run` (one command: whole mission on the fake robot), `real-run` (one command on the real UR5e, with checks and two confirmations), `sim-mission` (full mission on the fake robot with a rendered D435), `pickup` (integrated bringup), `mock` (synthetic backend), `next`/`run`/`status`
(mission stepping), `demo` (Gateway 2 representative path), `capture`/`record`. If you change it, keep
`tests/test_cli_routing.py` passing.

## Architecture (big picture)

- **Data flow:** D435 (realsense2_camera, or the rendered `sim_d435` in simulation) → `cable_pose_estimator` →
  `/cable_pose`, `/port_box_pose`, `/port_pose` in `base_link`, using the camera TF at each image's time.
  Optional `perception_backend:=yolo` associates learned classes with the existing geometric/depth poses;
  unmatched/ambiguous observations are withheld. Torch runs in an isolated Python 3.10 worker, keeping
  its dependencies out of ROS cv_bridge. Simulation defaults geometric. `mission_controller` consumes them. It drives
  motion only through `/motion/*` services (`move`, `named`, `stop`, `rearm`, `held_connector`,
  `insertion_contact`) and the gripper through the `/gripper_command` action (default mocks/measured-width) or
  `/gripper/control` (`gripper_interface: control`, FSR CLOSE contact required). It exposes `/mission/next|reset|stop`
  and the `/execute_task` action. The mock backend (`cablebot_bringup/mock_backend.py`) implements the same
  endpoints, so the mission code has no mock-specific branches.
- **Mission logic split:** `sequence.py` holds the pure step list and state machine. It is unit-tested
  without ROS. `mission_controller.py` holds the ROS side effects for each step. `geometry.py` holds the
  shared pose helpers used by the mission and `representative_path.py`.
- **Motion gates:** `cablebot_motion/src/motion_controller.cpp` (C++, MoveIt) only plans unless the request
  asks to execute and both the `execution_enabled` and `scene_ready` parameters are true. It also checks
  that required collision-scene objects are present. Launch files force or cap these gates in some modes
  (capture forces execution off; real mode caps velocity). Never loosen them as a workaround.
  Free-space planning: nearest collision-free IK goal, then Pilz PTP (straight joint-space,
  like UR movej), then two PTP segments, then OMPL RRTConnect (`docs/MOTION_PLANNING.md` §1a).
  The named home is the high D435 scan pose with an almost straight elbow, so the work
  configuration is set explicitly with `preferred_elbow_sign`/`preferred_wrist_sign`.
- **One robot model:** `cablebot_description/urdf/cablebot.urdf.xacro` (end_effector none/stub/gripper,
  table, workcell) is wrapped by `robot_sim.launch.py`. The driver's robot_state_publisher, MoveIt, the
  motion endpoint and RViz all use that identical model. Geometry comes from
  `cablebot_description/config/gripper.yaml` and `workcell.yaml`. Many values there are unmeasured
  placeholders (`measured: false`).
- **Configuration layering:** `pickup.launch.py` loads `cablebot_bringup/config/bringup.yaml`, or
  `bringup_config:=` for a copy in ignored `config/local/`. Unknown keys fail. Relative paths resolve from
  the YAML's directory. CLI launch arguments override YAML, then child launches (`robot_sim`, `sim_camera`,
  `d435`, `perception`, `gripper`, `mission`) receive only their whitelisted arguments. Node parameters come
  from the `pickup_config` ROS-params file, followed by a node-specific override file so `-p` and launch
  overrides win. To add a setting, update the YAML, the whitelist in `pickup.launch.py` and
  `tests/test_bringup_config.py`.
- **Gripper:** `cablebot_gripper` runs in disabled, mock or serial mode. In serial mode a single background
  reader talks to the Teensy firmware in `firmware/teensy_gripper/`. The host and firmware must agree on the
  protocol, which `test_gripper_transport.py` and `test_gripper_serial.py` (PTY) cover. Serial mode
  explicitly selects FSR sensing without arming. The FSR service mission checks telemetry health and
  CLOSE contact, propagates STOP and rearms on reset (`test_fsr_mission.py`, DDS domain 89). Contact
  is not cable retention. Firmware actuation is disabled by default.
- `src/cablebot_bringup/config/cablebot_sim.rviz` is generated by `scripts/make_sim_rviz.py`. Edit the
  generator, not the `.rviz` file.
