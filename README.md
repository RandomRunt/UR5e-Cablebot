# Cablebot — MTRN4231 Group A-3

UR5e cable handling on Ubuntu 22.04 LTS and ROS 2 Humble. The implemented mission picks up one labelled USB-A/RJ45 connector and carries it to a fixture staging waypoint. **Insertion, release and repeated cable handling are not implemented.** Physical pickup remains unverified.

## Camera roles

- **D435-only operation:** webcam acquisition and its waypoint detector are disabled by default. The old webcam code remains available for legacy use. The mission still requires `/workspace_waypoints`; a D435-based staging/fixture waypoint replacement is not implemented, so the physical mission cannot progress without a valid replacement publisher.
- **D435 RGB-D:** identify and localise the connector; the same RGB/depth pipeline is the intended home for individual port identification. **Port detection is currently unimplemented.** Black-object mode observes cable shape but cannot identify connector type and is rejected by the mission.

```mermaid
flowchart LR
    W[Legacy webcam — disabled] -.-> P[Legacy workspace detector]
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
| `cablebot_description` | UR5e/reference-table Xacro, mesh, scene geometry and optional custom-tool stub |
| `cablebot_perception` | Independent webcam waypoint and D435 RGB-D nodes, shared segmentation/projection algorithms |
| `cablebot_mission` | Eight-stage mission, manual stepping, task action and stop/reset handling |
| `cablebot_motion` | C++ MoveIt motion endpoint, execution gates and held-object collision proxy |
| `cablebot_gripper` | Disabled/mock/serial gripper action, high-level Teensy commands and FSR raw ADC telemetry |
| `cablebot_bringup` | Integrated and independent launches, central YAML, RViz, recording and explicit synthetic backend |

Nodes remain independently runnable even when they share a package. Node names (`port_locator`, `cable_pose_estimator`, `mission_controller`, `motion_controller`, `gripper_controller`), topics and YAML keys are unchanged.

The former cable/port perception packages are combined. Camera acquisition uses upstream drivers. The now-populated [description package](src/cablebot_description/README.md) provides the fake-mode table and tool extension point; deployment planning/calibration settings remain in `cablebot_bringup/config`. No measured camera registration or real gripper TCP is supplied.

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
scripts/cablebot.sh sim        # home: fake UR5e, table/boundaries, RViz; no devices
scripts/cablebot.sh pickup     # integrated: robot, cameras and mission; plan-only defaults
scripts/cablebot.sh capture    # stationary recording setup; execution disabled
scripts/cablebot.sh record     # requires live D435 colour + aligned depth
scripts/cablebot.sh workspace
scripts/cablebot.sh depth
```

## At-home planning (no hardware)

After building all seven packages (including `cablebot_description`), run from the repository root. No cameras, robot Ethernet or Teensy connection is needed.

**Terminal 1 — fake UR5e + table/boundaries + MoveIt + RViz:**

```bash
scripts/cablebot.sh sim
```

`sim` explicitly selects fake hardware and disables cameras, perception, mission and gripper, overriding machine-local launch defaults. It starts plan-only with `tool0`. Wait for `Simulation table + four safety boxes accepted by MoveIt` before planning. RViz shows the table and collision boundaries; empty camera displays can be disabled.

**Terminal 2 — plan a target:**

```bash
scripts/cablebot.sh plan 0.40 0.10 0.35
```

XYZ is in metres in `base_link`, with a fixed downward tool orientation. Success reports `Plan valid; not executed`; the current robot state stays stationary. Use RViz's **MotionPlanning → Plan** to explore goals and preview paths. Disable the empty camera displays if desired.

To animate the fake robot, stop terminal 1 and relaunch:

```bash
scripts/cablebot.sh sim execute:=true scene_ready:=true
```

Then run individually in terminal 2:

```bash
scripts/cablebot.sh move 0.40 0.10 0.35
scripts/cablebot.sh linear 0.40 0.10 0.30
```

Fake mode now includes the Burger Bot reference table and four thin collision boxes (back, side, front and ceiling), plus a folded startup pose below the ceiling. These are simulation reference dimensions, not measured Cablebot geometry. `scene_ready` asserts readiness of the simulated scene. The separate `mock` command tests mission sequencing with synthetic responses; it does not animate the robot.

See [PICKUP_TESTING.md](docs/PICKUP_TESTING.md) for independent tests, configuration, calibration, real robot setup, motion gates and hardware limitations. The [Teensy gripper guide](firmware/teensy_gripper/README.md) covers OPEN/CLOSE/HOME commands, pin-6 servo control and FSR readings on A0. Actuation requires verified firmware configuration; measured jaw/grip feedback and hardware validation remain outstanding. Measured camera/TCP calibration and validated collision geometry are required before pickup.

The [original design proposal](docs/ORIGINAL_DESIGN.md) is a historical reference; the system diagram above reflects the current package/runtime architecture. Future port identification, insertion/contact monitoring and seating verification require implementation and validation; reserved interface definitions do not establish working behaviour.

Use `scripts/cablebot.sh` as the single operational entrypoint. Redundant simulation/terminal wrappers and the obsolete architecture generator were removed. Calibration (`calibrate_webcam.py`) and RViz generation (`make_sim_rviz.py`) remain separate tools; environment setup and recording preflight remain shared helpers.

## Table setup and custom end-effector stub

`simulation_scene:=auto` (default) loads the table/safety boxes in fake mode only. Use `simulation_scene:=false` to restore the upstream empty-arm scene and upright startup pose. Real mode keeps its original model and rejects explicit reference-scene/stub options. These MoveIt collision boxes are software planning obstacles, not certified UR safety planes.

To try a custom-tool placeholder, stop the previous simulation and launch:

```bash
scripts/cablebot.sh sim end_effector_stub:=true tcp_link:=gripper_tcp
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

No robot or cameras are needed for these commands. High-level completion is not measured grip; the existing mission's jaw-width/grip action remains separate. FSR data reports contact loading; retained grip remains unverified.
