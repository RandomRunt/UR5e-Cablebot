# Cablebot — MTRN4231 Group A-3

UR5e cable handling on Ubuntu 22.04 LTS and ROS 2 Humble. The implemented mission picks up one labelled USB-A/RJ45 connector and carries it to a fixture staging waypoint. **Insertion, release and repeated cable handling are not implemented.** Physical pickup remains unverified.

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

The diagram shows the six packages, independent nodes, camera feeds, mission interfaces and hardware boundaries. D435 port detection is marked unimplemented; mock endpoints are explicitly synthetic.

## Packages

| Package | Responsibility |
| --- | --- |
| `cablebot_interfaces` | Shared messages, services and actions |
| `cablebot_perception` | Independent webcam waypoint and D435 RGB-D nodes, shared segmentation/projection algorithms |
| `cablebot_mission` | Eight-stage mission, manual stepping, task action and stop/reset handling |
| `cablebot_motion` | C++ MoveIt motion endpoint, execution gates and held-object collision proxy |
| `cablebot_gripper` | Disabled/mock/serial gripper action, high-level Teensy commands and INA219 telemetry |
| `cablebot_bringup` | Integrated and independent launches, central YAML, RViz, recording and explicit synthetic backend |

Nodes remain independently runnable even when they share a package. Node names (`port_locator`, `cable_pose_estimator`, `mission_controller`, `motion_controller`, `gripper_controller`), topics and YAML keys are unchanged.

The former cable/port perception packages are combined. The empty camera, static-frame, UI, verification, description and MoveIt-config scaffolds, alternative OpenCV webcam driver and unfinished full manipulation controller were removed. Camera acquisition uses upstream drivers. Deployment planning overrides belong in `cablebot_bringup/config`; add a populated `cablebot_description` package when measured gripper/TCP/mount geometry is available. Calibrated fixed-camera TF can be launched with the upstream `tf2_ros` static transform publisher; moving mounts need the robot TF chain. No placeholder transforms are supplied.

## Build and run

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
scripts/cablebot.sh mock       # terminal 1: synthetic observations/hardware
scripts/cablebot.sh next       # terminal 2: one stage; repeat eight times
```

When upgrading an existing checkout, use a clean Humble terminal and move old `build/`, `install/` and `log/` directories outside the workspace before rebuilding. Old generated package indexes can retain removed names. Do not source an old workspace overlay before the migration build. Local `config/local/*.yaml` node parameters remain compatible.

```bash
scripts/cablebot.sh pickup     # fake UR5e, cameras, plan-only defaults
scripts/cablebot.sh capture    # stationary recording setup; execution disabled
scripts/cablebot.sh record     # requires live camera frames before recording
scripts/cablebot.sh webcam -p device:=/dev/video0
scripts/cablebot.sh workspace
scripts/cablebot.sh depth
```

## At-home planning (no hardware)

After building, run from the repository root. No cameras, robot Ethernet or Teensy connection is needed.

**Terminal 1 — fake UR5e + MoveIt + RViz:**

```bash
scripts/cablebot.sh pickup \
  robot_mode:=fake launch_robot:=true launch_rviz:=true \
  launch_webcam:=false launch_d435:=false launch_perception:=false \
  launch_gripper:=false launch_mission:=false \
  tcp_link:=tool0 execute:=false scene_ready:=false
```

**Terminal 2 — plan a target:**

```bash
scripts/cablebot.sh plan 0.40 0.10 0.35
```

XYZ is in metres in `base_link`, with a fixed downward tool orientation. Success reports `Plan valid; not executed`; the current robot state stays stationary. Use RViz's **MotionPlanning → Plan** to explore goals and preview paths. Disable the empty camera displays if desired.

To animate the fake robot, stop terminal 1 and rerun its command with `execute:=true scene_ready:=true`, keeping `robot_mode:=fake`. Then:

```bash
scripts/cablebot.sh move 0.40 0.10 0.35
scripts/cablebot.sh linear 0.40 0.10 0.30
```

These are empty-arm fake-hardware tests: the default scene has no measured table, fixture or gripper geometry. `scene_ready` asserts readiness of the simulated scene. The separate `mock` command tests mission sequencing with synthetic responses; it does not animate the robot.

See [PICKUP_TESTING.md](docs/PICKUP_TESTING.md) for independent tests, configuration, calibration, real robot setup, motion gates and hardware limitations. The [Teensy gripper guide](firmware/teensy_gripper/README.md) covers OPEN/CLOSE/HOME commands, pin-6 servo control and INA219 voltage/current/power telemetry. Actuation requires verified firmware configuration; measured jaw/grip feedback and hardware validation remain outstanding. Measured camera/TCP calibration and validated collision geometry are required before pickup.

The [original design proposal](docs/ORIGINAL_DESIGN.md) is a historical reference; the system diagram above reflects the current package/runtime architecture. Future port identification, insertion/contact monitoring and seating verification require implementation and validation; reserved interface definitions do not establish working behaviour.

Use `scripts/cablebot.sh` as the single operational entrypoint. Redundant simulation/terminal wrappers and the obsolete architecture generator were removed. Calibration (`calibrate_webcam.py`) and RViz generation (`make_sim_rviz.py`) remain separate tools; environment setup and recording preflight remain shared helpers.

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
