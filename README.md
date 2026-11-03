# Cablebot — MTRN4231 Group A-3

UR5e cable handling on Ubuntu 22.04 LTS and ROS 2 Humble. The mission picks up one labelled USB-A/RJ45 connector, rotates it and inserts it 10 mm into the matching upward-facing port taken from the URDF, releases it and returns home (optionally repeating). Insertion is position-only. The cycle passes in fake-hardware simulation; physical operation remains unverified.

## Camera roles

- **Webcam:** locate the cable and port fixture in the scene and generate coarse staging waypoints using measured table calibration. The fixture waypoint includes a configurable XY standoff.
- **D435 RGB-D:** identify and localise the connector; the same RGB/depth pipeline is the intended home for individual port identification. **Port detection is currently unimplemented.** Black-object mode observes cable shape but cannot identify connector type and is rejected by the mission.

```mermaid
flowchart LR
    W[Webcam / V4L2] --> P[Workspace detector]
    D[D435 / realsense2_camera] --> R[RGB-D detector]
    P -->|/workspace_waypoints| M[Mission]
    R -->|/cable_pose| M
    M --> C[Motion endpoint / MoveIt / UR driver]
    M --> G[Gripper / Teensy]
```

## System diagram

[Editable draw.io diagram](system_architecture.drawio) · [PNG preview](system_architecture.drawio.png)

The diagram shows the seven packages, independent nodes, camera feeds, mission interfaces and hardware boundaries. D435 port detection is marked unimplemented; mock endpoints are explicitly synthetic.

## Packages

| Package | Responsibility |
| --- | --- |
| `cablebot_interfaces` | Shared messages, services and actions |
| `cablebot_description` | UR5e + CAD-based Cablebot gripper Xacro, PC/backplate/port/cable frames, reference table, scene geometry |
| `cablebot_perception` | Independent webcam waypoint and D435 RGB-D nodes, shared segmentation/projection algorithms |
| `cablebot_mission` | Full pick-insert-release mission, manual stepping, task action, stop/reset handling, Gateway 2 representative path |
| `cablebot_motion` | C++ MoveIt motion endpoint (OMPL RRTConnect, Cartesian, named home), execution gates, held-object collision proxy |
| `cablebot_gripper` | Disabled/mock/serial gripper action, high-level Teensy commands and INA219 telemetry |
| `cablebot_bringup` | Integrated and independent launches, central YAML, RViz, recording and explicit synthetic backend |

Nodes remain independently runnable even when they share a package. Node names (`port_locator`, `cable_pose_estimator`, `mission_controller`, `motion_controller`, `gripper_controller`), topics and YAML keys are unchanged.

The former cable/port perception packages are combined. Camera acquisition uses upstream drivers. The now-populated [description package](src/cablebot_description/README.md) provides the fake-mode table and tool extension point; deployment planning/calibration settings remain in `cablebot_bringup/config`. No measured camera registration or real gripper TCP is supplied.

## Build and run

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
scripts/cablebot.sh mock       # terminal 1: synthetic observations/hardware
scripts/cablebot.sh next       # terminal 2: one stage; repeat thirteen times
```

When upgrading an existing checkout, use a clean Humble terminal and move old `build/`, `install/` and `log/` directories outside the workspace before rebuilding. Old generated package indexes can retain removed names. Do not source an old workspace overlay before the migration build. Local `config/local/*.yaml` node parameters remain compatible.

```bash
scripts/cablebot.sh sim        # home: fake UR5e, table/boundaries, RViz; no devices
scripts/cablebot.sh pickup     # integrated: robot, cameras and mission; plan-only defaults
scripts/cablebot.sh capture    # stationary recording setup; execution disabled
scripts/cablebot.sh record     # requires live camera frames before recording
scripts/cablebot.sh webcam -p device:=/dev/video0
scripts/cablebot.sh workspace
scripts/cablebot.sh depth
```

## Motion planning and visualisation (Gateway 2)

UR5e + custom gripper model, PC/backplate collision scene, TF frames, free-space moves
as straight joint-space Pilz PTP motions (OMPL RRTConnect fallback), Cartesian alignment, the representative path
Home → Approach → Pick → Move-to-PC → Align, RViz configuration and the real UR5e test
procedure: see **[docs/MOTION_PLANNING.md](docs/MOTION_PLANNING.md)**.

```bash
scripts/cablebot.sh sim execute:=true scene_ready:=true velocity_scale:=0.5   # terminal 1
scripts/cablebot.sh demo -p execute:=true                                      # terminal 2
```

## At-home planning (no hardware)

After building all seven packages (including `cablebot_description`), run from the repository root. No cameras, robot Ethernet or Teensy connection is needed.

**Terminal 1 — fake UR5e + table/boundaries + MoveIt + RViz:**

```bash
scripts/cablebot.sh sim
```

`sim` explicitly selects fake hardware and disables cameras, perception, mission and gripper, overriding machine-local launch defaults. It starts plan-only with the Cablebot gripper (`gripper_tcp`) and the PC/backplate workcell. Wait for `Collision objects accepted by MoveIt: ...` before planning. RViz shows the table and collision boundaries; empty camera displays can be disabled.

**Terminal 2 — plan a target:**

```bash
scripts/cablebot.sh plan 0.40 0.10 0.35
```

XYZ is in metres in `base_link`; the gripper keeps its current orientation (only the position changes). Success reports `Plan valid; not executed`; the current robot state stays stationary. Use RViz's **MotionPlanning → Plan** to explore goals and preview paths. Disable the empty camera displays if desired.

To animate the fake robot, stop terminal 1 and relaunch:

```bash
scripts/cablebot.sh sim execute:=true scene_ready:=true
```

Then run individually in terminal 2:

```bash
scripts/cablebot.sh move 0.40 0.10 0.35
scripts/cablebot.sh linear 0.40 0.10 0.30
```

Fake mode now includes the Burger Bot reference table and four thin collision boxes (back, side, front and ceiling), plus a startup pose at the motion home (below the ceiling). These are simulation reference dimensions, not measured Cablebot geometry. `scene_ready` asserts readiness of the simulated scene. The separate `mock` command tests mission sequencing with synthetic responses; it does not animate the robot.

See [PICKUP_TESTING.md](docs/PICKUP_TESTING.md) for independent tests, configuration, calibration, real robot setup, motion gates and hardware limitations. The [Teensy gripper guide](firmware/teensy_gripper/README.md) covers OPEN/CLOSE/HOME commands, pin-6 servo control and INA219 voltage/current/power telemetry. Actuation requires verified firmware configuration; measured jaw/grip feedback and hardware validation remain outstanding. Measured camera/TCP calibration and validated collision geometry are required before pickup.

The [original design proposal](docs/ORIGINAL_DESIGN.md) is a historical reference; the system diagram above reflects the current package/runtime architecture. Future port identification, insertion/contact monitoring and seating verification require implementation and validation; reserved interface definitions do not establish working behaviour.

Use `scripts/cablebot.sh` as the single operational entrypoint. Redundant simulation/terminal wrappers and the obsolete architecture generator were removed. Calibration (`calibrate_webcam.py`) and RViz generation (`make_sim_rviz.py`) remain separate tools; environment setup and recording preflight remain shared helpers.

## Table setup, gripper and end-effector stub

`simulation_scene:=auto` (default) loads the table/safety boxes in fake mode only; real mode may opt in with `simulation_scene:=true` after checking the boxes against the bench. `workcell:=true` (default) adds the PC/backplate collision objects and port/cable frames in both modes. `end_effector:=gripper` (default) uses the CAD-based Cablebot gripper; `end_effector:=none` gives the upstream empty arm. Use `simulation_scene:=false` to restore the upstream scene and upright startup pose. These MoveIt collision boxes are software planning obstacles, not certified UR safety planes.

To try the older orange placeholder instead of the gripper, stop the previous simulation and launch:

```bash
scripts/cablebot.sh sim end_effector:=stub
```

To restore the upstream scene/startup instead:

```bash
scripts/cablebot.sh sim simulation_scene:=false
```

The placeholder is disabled by default. The orange 80×80×120 mm box and 120 mm TCP offset are **unmeasured simulation placeholders**, not your actual gripper. Edit [end_effector_stub.xacro](src/cablebot_description/urdf/end_effector_stub.xacro) when your CAD, collision geometry and measured TCP are available. The stub does not animate its jaws or connect to Teensy.

The default table visual omits the reference depth camera, its cable and printed mount; the original OBJ is retained. See [description setup, mesh editing and provenance](src/cablebot_description/README.md) for dimensions and file ownership. The table mesh and safety-box values come from [MTRN4231 Burger Bot](https://github.com/jacobRaw/MTRN4231_burger_bot/tree/main/src), pinned to commit `2978263ea83b0ee9cd9fb49e23a5c799b5f3a8c2`. The motion endpoint requires all five scene objects before planning; loading them does not enable execution or assert deployment readiness.

## Gripper / Teensy bench testing

Your Arduino code can own `OPEN`, `CLOSE`, `HOME`, `STOP` and `REARM`; ROS communicates over newline JSON. See the [wiring, firmware configuration and command contract](firmware/teensy_gripper/README.md). After configuring/uploading the firmware:

```bash
# Terminal 1:
scripts/cablebot.sh gripper-serial -p serial_device:=/dev/ttyACM0 -p command_enabled:=true
# Terminal 2 (commands individually):
scripts/cablebot.sh gripper-telemetry  # Ctrl-C before the next command
scripts/cablebot.sh gripper-rearm
scripts/cablebot.sh gripper-open
scripts/cablebot.sh gripper-close
scripts/cablebot.sh gripper-home
scripts/cablebot.sh gripper-stop
```

No robot or cameras are needed for these commands. High-level completion is not measured grip; the existing mission's jaw-width/grip action remains separate. INA219 data is electrical telemetry, not grasp confirmation.
