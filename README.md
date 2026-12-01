# Cablebot: autonomous cable pickup and port insertion with a UR5e

MTRN4231 Group A-3. A UR5e with a custom rack-and-pinion gripper and an eye-in-hand Intel RealSense D435 finds USB-A and Ethernet (RJ45) cables lying on a table, picks each one up by its plug, finds a matching free port on a port box, and inserts the plug under wrist-force feedback.

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [System Architecture](#2-system-architecture)
3. [Technical Components](#3-technical-components)
4. [Installation and Setup](#4-installation-and-setup)
5. [Running the System](#5-running-the-system)
6. [Results and Demonstration](#6-results-and-demonstration)
7. [Discussion and Future Work](#7-discussion-and-future-work)
8. [Contributors and Roles](#8-contributors-and-roles)
9. [Repository Structure](#9-repository-structure)
10. [References and Acknowledgements](#10-references-and-acknowledgements)

## 1. Project Overview

**Problem and customer.** Plugging cables into equipment is repetitive manual work in PC assembly lines, test benches and server rooms. The intended customer is a technician or integrator who wants a robot cell to connect loose cables to a device under test without fixturing each cable by hand. The cables may lie anywhere on the table in any orientation, and the port box may be moved between runs.

**What the robot does.**

- Scans the table from a home pose and detects every cable, its plug type (USB-A or RJ45), its plug direction, the port boxes and their ports.
- Moves above the chosen cable, takes a close-up to refine the grasp, descends until the finger tips touch the table (wrist force), and closes the gripper until the finger force sensor registers the plug.
- Carries the plug above the port box, re-detects the ports from close range, and takes a second look from straight above the chosen port.
- Turns the plug to point down and presses it into the port. The wrist force sensor decides whether the plug went into the opening, hit the box surface, or jammed. On a miss the robot searches a grid around the target.
- Releases, retreats, marks the port as filled and continues with the next cable until no cable or free port is left.
- Is operated from one command or from a browser dashboard, where the operator can click a cable and a port on a live top-down map to choose the pair.

**Demonstration video.**

> **TODO (team):** add a 10-30 s video of one full cycle (scan, pick, insert, release) with the dashboard or RViz visible, and link it here, for example `[Full cycle video](https://...)`.

## 2. System Architecture

Seven ROS 2 Humble packages. The mission node contains no hardware-specific code: it talks to motion only through `/motion/*` services and to the gripper only through `/gripper/*`, so the same mission runs against the real robot, the fake robot or a mock backend.

### 2.1 Nodes, topics, services and actions

```mermaid
flowchart LR
  subgraph HW[Hardware]
    D435[RealSense D435]
    UR[UR5e]
    Teensy[Teensy 4.1 + servo + FSR]
  end

  subgraph Upstream[Upstream nodes]
    RS([realsense2_camera])
    MG([move_group])
    URD([ur_robot_driver / ros2_control])
  end

  YOLO([yolo_detector])
  CPE([cable_pose_estimator])
  MC([mission_controller])
  MOT([motion_controller])
  GC([gripper_controller])
  PM([pose_markers])
  GV([gripper_visual])
  LM([launch_manager])
  TCP([tcp_pose])
  WEB[Browser dashboard<br/>rosbridge + web_video_server]
  RVIZ[RViz]

  D435 --> RS
  RS -- "colour, aligned depth, camera_info" --> YOLO
  RS -- "colour, aligned depth, camera_info" --> CPE
  YOLO -- "/yolo/cable_pose, /yolo/port_pose" --> CPE
  CPE -- "/cable_pose, /port_box_pose, /port_pose" --> MC
  CPE -- "/cable_pose, /port_box_pose, /port_pose" --> PM
  MC -- "srv /motion/move, /motion/named,<br/>/motion/stop, /motion/rearm,<br/>/motion/held_connector,<br/>/motion/insertion_contact,<br/>/motion/table_contact" --> MOT
  MC -- "srv /gripper/control, /gripper/rearm" --> GC
  GC -- "/gripper/telemetry, /gripper_state" --> MC
  MC -- "srv /apply_planning_scene" --> MG
  MOT -- "MoveGroup action, /compute_ik,<br/>/check_state_validity" --> MG
  MG -- "FollowJointTrajectory action" --> URD
  URD <--> UR
  URD -- "/force_torque_sensor_broadcaster/wrench" --> MC
  URD -- "/joint_states, /tf" --> MG
  GC <-- "USB serial, JSON lines" --> Teensy
  WEB -- "srv /mission/next, /mission/select,<br/>/mission/next_cable, /mission/continue,<br/>/mission/home, /mission/reset, /mission/stop" --> MC
  MC -- "/task_status, /mission/targets" --> WEB
  WEB -- "srv /launcher/start, /launcher/stop" --> LM
  TCP -- "/dashboard/tcp_pose" --> WEB
  PM -- "/cablebot/markers" --> RVIZ
  PM -- "/cablebot/markers" --> WEB
  GV -- "/cablebot/gripper" --> RVIZ
  MOT -- "/display_planned_path, /motion/target_pose" --> RVIZ
```

The mission also offers the `/execute_task` action (`ExecuteTask`) for running whole cycles with stage feedback; the command-line `sim-run` and `real-run` use it.

### 2.2 Package-level architecture

```mermaid
flowchart TB
  bringup["<b>cablebot_bringup</b><br/>launch files, bringup.yaml, RViz configs,<br/>web dashboard, launch_manager, pose_markers,<br/>gripper_visual, tcp_pose, simulation nodes"]
  perception["<b>cablebot_perception</b><br/>yolo_detector, cable_pose_estimator"]
  mission["<b>cablebot_mission</b><br/>mission_controller, sequence.py,<br/>targets.py, geometry.py"]
  motion["<b>cablebot_motion</b><br/>motion_controller (C++, MoveIt 2)"]
  gripper["<b>cablebot_gripper</b><br/>gripper_controller"]
  description["<b>cablebot_description</b><br/>URDF/xacro, gripper and workcell geometry"]
  interfaces["<b>cablebot_interfaces</b><br/>msg / srv / action"]

  bringup -- launches --> perception
  bringup -- launches --> mission
  bringup -- launches --> motion
  bringup -- launches --> gripper
  perception -- "/cable_pose, /port_box_pose, /port_pose" --> mission
  mission -- "/motion/* services" --> motion
  mission -- "/gripper/* services" --> gripper
  gripper -- "/gripper/telemetry" --> mission
  description -- "one robot model for driver, MoveIt, RViz" --> motion
  description --> bringup
  interfaces -.-> perception
  interfaces -.-> mission
  interfaces -.-> motion
  interfaces -.-> gripper
  interfaces -.-> bringup
```

A more detailed, editable version is in [`system_architecture.drawio`](system_architecture.drawio).

### 2.3 Closed-loop state machine

The stage list lives in [`sequence.py`](src/cablebot_mission/cablebot_mission/sequence.py) as a pure state machine (unit-tested without ROS). Every transition below is driven by a sensor reading, not by a timer.

```mermaid
stateDiagram-v2
  [*] --> home
  home --> scan_workspace
  scan_workspace --> move_cable: cable with plug direction and box seen
  scan_workspace --> scan_workspace: not seen, try lower / closer scan pose
  scan_workspace --> complete: no cable or no free port left
  move_cable --> observe_depth
  observe_depth --> open_gripper: close-up fixes grasp point and plug type
  open_gripper --> approach
  approach --> close_gripper: table contact felt (wrist force)
  close_gripper --> lift: FSR threshold or stall
  lift --> move_fixture
  move_fixture --> observe_ports
  observe_ports --> refine_port: open port of the plug type seen 3 times
  observe_ports --> home_rescan: box shows no free port of this type
  refine_port --> move_insert
  move_insert --> pre_insert
  move_insert --> home_rescan: approach blocked at planning
  pre_insert --> insert
  home_rescan --> move_fixture: rescan from home, pick another box or side
  insert --> insert: surface hit, search next grid point
  insert --> release: plug seated (force and depth)
  insert --> failed: not seated, plug lifted out
  release --> retreat
  retreat --> return_home
  return_home --> scan_workspace: next cable
  failed --> home: operator presses Continue
  complete --> [*]
```

Any other stage failure is retried up to three times (with a motion rearm and, if the robot program stopped while the safety state is normal, a program resend) before the mission reports `failed` with the reason. Protective and emergency stops are never cleared automatically.

### 2.4 Node descriptions

| Node | Package | Function |
| --- | --- | --- |
| `yolo_detector` | `cablebot_perception` | Runs the team-trained YOLO model on the D435 colour image and publishes cable-plug and port detections (type, confidence, camera-frame position) on `/yolo/*`. |
| `cable_pose_estimator` | `cablebot_perception` | Finds port boxes and cable outlines from depth and colour, fuses them with the YOLO detections, converts everything to `base_link` using TF at the image timestamp, and publishes `/cable_pose`, `/port_box_pose`, `/port_pose`. |
| `mission_controller` | `cablebot_mission` | Runs the 17-stage sequence, chooses cable/port/box, monitors wrist force and FSR, handles retries, rescans and operator choices. Serves `/mission/*` and `/execute_task`. |
| `representative_path` | `cablebot_mission` | Stand-alone nine-stage motion demo (home, approach, pick, lift, move, align, retreat, home) used to validate motion without perception. |
| `motion_controller` | `cablebot_motion` | C++ MoveIt 2 endpoint. Free-space moves: deterministic IK candidate, then Pilz PTP, then OMPL RRTConnect. Straight moves: checked Cartesian paths. Enforces the execution, scene and collision gates. |
| `gripper_controller` | `cablebot_gripper` | Owns the Teensy serial link. Gated OPEN/CLOSE/HOME, STOP/REARM, FSR-guided closing, telemetry watchdog and automatic recovery when the device drops off USB. |
| `pose_markers` | `cablebot_bringup` | Turns detections and targets into RViz/dashboard markers with confidence labels. |
| `gripper_visual` | `cablebot_bringup` | Publishes the gripper fingers as moving mesh markers from the commanded opening. |
| `simulation_scene` | `cablebot_bringup` | Loads the table, walls and port-box collision objects into the MoveIt planning scene. |
| `launch_manager` | `cablebot_bringup` | Starts and stops a simulation or real-robot session from the dashboard and runs the real-robot pre-flight checks. |
| `tcp_pose` | `cablebot_bringup` | Publishes the TCP pose at 5 Hz for the dashboard map. |
| `sim_d435`, `mock_backend` | `cablebot_bringup` | Simulation only: a rendered RGB-D camera with a stand-in wrist force, and a synthetic backend for mission tests. |

Upstream nodes: `realsense2_camera`, `ur_robot_driver`, `move_group`, `robot_state_publisher`, `rosbridge_websocket`, `web_video_server`.

### 2.5 Custom interfaces (`cablebot_interfaces`)

| Interface | Type | Purpose |
| --- | --- | --- |
| `ConnectorDetection` | msg | One cable plug: id, type, plug pose, grasp pose, confidence, and whether the plug direction is resolved. |
| `PortDetection` | msg | One port opening: id, type, pose (+z into the port, +y along its wide side), confidence. |
| `BoxDetection` | msg | A port box: pose of the top-face centre, length, width, confidence. |
| `GripperTelemetry` | msg | Raw FSR ADC and voltage, commanded servo pulse, fault and sensor-mode flags from the Teensy. |
| `GripperState` | msg | Jaw width, object-detected and fault flags (mock and action interface). |
| `MoveToPose` | srv | Pose goal for `/motion/move`: free-space or Cartesian, plan-only or execute, an optional `follow_up` straight line the chosen IK solution must also allow, and an optional slower velocity scale. Returns the achieved path fraction. |
| `MoveToNamed` | srv | Named joint target (for example `home`) for `/motion/named`. |
| `GripperControl` | srv | OPEN / CLOSE / HOME for `/gripper/control`; reports completion and FSR contact flags. |
| `SelectTarget` | srv | Operator's cable and port choice from the dashboard map (`/mission/select`). |
| `StartSession` | srv | Start a `sim` or `real` session from the dashboard (`/launcher/start`). |
| `ExecuteTask` | action | Run the mission; feedback is the current stage and completed count. |
| `ManipulateCable`, `VerifyConnection` | action, srv | Reserved; no server implements them. |

## 3. Technical Components

### 3.1 Computer vision

The D435 is mounted on the gripper (eye-in-hand), so every detection is converted to `base_link` with the camera transform at the image timestamp.

1. **YOLO detection.** `yolo_detector` runs a team-trained Ultralytics YOLO model (`models/cablebot_yolo.pt`, four classes: USB-A plug, RJ45 plug, USB-A port, RJ45 port) on the colour image at a confidence threshold of 0.3. Each detection is deprojected with the aligned depth.
2. **Geometry from depth.** `scene_detection.py` finds box-sized raised blocks in the depth image (the port boxes, nearest first) and dark, thin, table-height shapes (the cable wires). Darkness is judged relative to the table colour measured in the same frame, which made wire detection robust to the lab lighting.
3. **Fusion.** A YOLO plug gives the cable type and grasp position; the geometric outline within 3 cm gives the plug direction (pointing away from the rest of the wire). Port height and orientation come from the detected box top, because depth inside a port opening is unreliable. Ports are assigned to the box they lie on.
4. **Voting.** The mission requires three agreeing, fresh detections taken after the arm stopped. Plug type is taken from the close-up, and a port's type from the majority label across close-up frames, because single-frame labels were sometimes wrong.

Vision therefore supplies the grasp pose and yaw, the port target, the choice of box, and which ports are already filled (a plug seen within 1 cm of a port closes it).

### 3.2 Custom end-effector

A servo-driven double rack-and-pinion parallel gripper with PTFE-lined jaws, mounted with the D435 on a 150 x 90 x 5 mm plate bolted to the UR5e flange.

> **TODO (team):** add a photo of the assembled gripper on the robot, a CAD render and the engineering drawing here (for example under `docs/media/`).

| Item | Detail |
| --- | --- |
| Mechanism | One servo turns a 10-tooth spur gear that drives two opposed racks, so both fingers move symmetrically. |
| Parts | 3D-printed front and back housing, left and right finger, spur gear ([`gripper/STL`](gripper/STL)); flange housing and mount insert ([`gripper/CAD`](gripper/CAD), STEP). |
| Size | Body 119 x 72 x 86 mm, fingers 31 mm long, 163 mm from the flange face to the finger tips (confirmed by a table-touch test within about 2 mm). |
| Actuator and sensing | SF3218MG servo on Teensy pin 6 with its own supply; a force-sensitive resistor (FSR) under a jaw pad, read through a 10 kΩ divider on pin A0. |
| Controller | Teensy 4.1, firmware in [`firmware/teensy_gripper`](firmware/teensy_gripper) (wiring and bench tests in its README). |

**Assembly.** Press the servo into the back housing, fit the spur gear to the servo horn, slide the two racks (fingers) in so they mesh on opposite sides of the gear at equal opening, close the front housing, and bolt the housing to the plate at the end opposite the camera.

**Control and integration.** The host sends JSON lines over USB serial (`SET_SENSOR_MODE`, `REARM`, `OPEN`, `CLOSE`, `HOME`, `STOP`); the firmware holds the commanded angle, streams FSR telemetry, and latches a stop on faults or USB loss. `gripper_controller` exposes this as `/gripper/control`, `/gripper/stop`, `/gripper/rearm` and `/gripper/telemetry`. Open and closed angles (130° and 60° on our bench) are configuration values. In the robot model the gripper appears as collision boxes plus the CAD meshes, with a `gripper_tcp` frame between the finger pads; a gripped plug is attached to the planning scene as a held object.

### 3.3 System visualisation

- **RViz** shows the live robot and gripper (fingers move with the commanded opening), the MoveIt planning scene (table, walls, detected port boxes, held plug), live `detected_*` TF frames, detection markers with type and confidence, the current motion target and every planned path before it runs. This demonstrates that the robot's internal model matches what the camera sees.
- **Browser dashboard** (`http://localhost:8000`) shows a top-down workspace map drawn to scale from the same planning scene and markers, both camera streams (raw and YOLO-annotated), the mission stage list with failure reasons, wrist-force and FSR charts, and the ROS log. Filled ports are crossed out and ports too close to a filled one are ringed. The operator can click a cable and a port to override the automatic pairing.

> **TODO (team):** add a screenshot of the dashboard and of RViz during a run.

### 3.4 Closed-loop operation

| Feedback | Sensor | How behaviour adapts |
| --- | --- | --- |
| Visual re-observation | D435 | Targets are never hard-coded. The cable is re-detected from close range before the grasp, and the port from above the box and again from straight above the port. Moving the cable or the box between cycles changes the motion. |
| Table contact | UR5e wrist force/torque | The grasp descent stops when vertical force rises 4 N above its resting value, so the fingers grip at the real table height instead of the modelled one. |
| Grip force | FSR in the jaw | After closing, the servo steps further in 2° increments until the FSR reaches its threshold or stops changing. |
| Insertion force and depth | Wrist force/torque + TCP pose | The press stops at a force limit. Depth at the stop classifies the result: box surface (miss), seated, or jammed. A miss triggers a grid search (1 mm steps to 2 mm, 2 mm steps to 8 mm), and the offset that worked is used as the starting point for the next insertion. |
| Planning feedback | MoveIt | A port approach refused at planning sends the robot home to rescan, then to the other approach side or another box. |
| Robot state | UR dashboard | If the robot program stops in a normal safety state it is resent and the stage retried. |

## 4. Installation and Setup

### 4.1 Requirements

- **Ubuntu 22.04 LTS and ROS 2 Humble only.** The scripts refuse any other OS or sourced ROS distribution.
- UR5e with the External Control URCap (PolyScope 5), Intel RealSense D435 on a **USB 3** port, Teensy 4.1 gripper controller.

### 4.2 Dependencies and workspace

```bash
# 1. ROS packages
sudo apt update
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-ur \
  ros-humble-pilz-industrial-motion-planner ros-humble-realsense2-camera \
  ros-humble-rosbridge-suite ros-humble-web-video-server \
  python3-colcon-common-extensions python3-rosdep

# 2. Clone and build
git clone git@github.com:UNSW-MTRN4231/MTRN4231-A-3-Cablebot.git ~/cablebot_ws
cd ~/cablebot_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
PYTHONNOUSERSITE=1 colcon build --symlink-install

# 3. YOLO runtime (CPU-only PyTorch in a private folder; the system Python is untouched)
T=~/.local/share/cablebot_yolo
/usr/bin/python3 -m pip install --no-cache-dir --target $T \
  --index-url https://download.pytorch.org/whl/cpu --extra-index-url https://pypi.org/simple \
  torch torchvision "numpy<2"
/usr/bin/python3 -m pip install --no-cache-dir --no-deps --target $T \
  ultralytics ultralytics-thop tqdm polars
```

`pilz_industrial_motion_planner` matters: without it every free-space move falls back to randomised OMPL paths.

### 4.3 Hardware setup

| Device | Setup |
| --- | --- |
| UR5e | Wired Ethernet on the robot's subnet (lab robot `192.168.0.100`, PC `192.168.0.x`). Install the External Control URCap and put the pendant in **Remote Control**; the driver runs in headless mode and sends the program itself. |
| D435 | Plug into a USB 3 port. `lsusb` must show `8086:0b07` and `rs-enumerate-devices` must list the camera. On USB 2 the frame rate is too low for the mission. |
| Teensy 4.1 | Flash `firmware/teensy_gripper/teensy_gripper.ino` (Teensyduino, ArduinoJson 7, Servo). Add your user to the `dialout` group. Use the stable `/dev/serial/by-id/...` path in the configuration. |

### 4.4 Configuration and calibration

All settings are in one YAML file. `src/cablebot_bringup/config/bringup.yaml` holds the safe defaults (fake robot, plan-only); [`config/local/bringup.yaml`](config/local/bringup.yaml) holds our bench's real-robot settings. Unknown keys are rejected at launch. Before using it on another setup, check:

| Setting | Meaning |
| --- | --- |
| `robot_ip`, `robot_calibration` | Robot address and kinematics file. Extract yours with `ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=<ip> target_filename:=config/local/ur5e_calibration.yaml` (the tracked file holds nominal UR5e values). |
| `gripper_serial`, `open_angle_deg`, `close_angle_deg` | Teensy device path and jaw angles. |
| `named_targets.home` | Scan pose; must match the pendant home. |
| `pickup_orientation_calibrated`, `payload_geometry_configured` | Operator assertions. `real-run` refuses to start until both are true. |
| `port_offset_*`, `insertion_stop_force_*`, `fsr_close_threshold` | Bench-tuned insertion offsets, force limits and grip threshold. |

Geometry is in `src/cablebot_description/config/gripper.yaml` (TCP, collision boxes) and `workcell.yaml` (camera mount on `tool0`, port sizes). The eye-in-hand camera transform in `workcell.yaml` is assumed to be calibrated for your mount. No environment variables need to be set by hand; `scripts/env.sh` sources ROS and the workspace.

## 5. Running the System

Everything goes through one operator script, which sources the environment itself.

### 5.1 Real robot (single command)

```bash
cd ~/cablebot_ws
scripts/cablebot.sh web-real      # dashboard: starts everything and opens http://localhost:8000
# or, without the browser:
scripts/cablebot.sh real-run      # runs the whole mission from the terminal
```

Either command checks the configuration and devices, launches the UR driver, MoveIt, camera, perception, gripper and mission, waits for a valid plan to home, and powers on the robot and sends its program if needed. With `web-real`, press **Insert one cable** or **Insert all cables** in Mission control; optionally click a cable and a port on the map first. `real-run` counts down 5 s and runs the full cycle. Ctrl-C calls `/motion/stop` and `/mission/stop` and shuts everything down. Keep a hand on the emergency stop.

### 5.2 Simulation (no hardware)

```bash
scripts/cablebot.sh sim-run perception_detector:=yolo sim_fake_yolo:=true
```

This runs the same mission on a fake UR5e with a rendered D435 and a mock gripper. The trained model does not detect rendered images, so `sim_fake_yolo` publishes labelled ground truth on `/yolo/*`. `scripts/cablebot.sh web` starts the dashboard alone; choose **Sim** and **Start** in its header.

### 5.3 Expected behaviour and output

The robot goes home, scans, picks the cable, inserts it and returns home, then repeats until nothing is left. Representative mission log lines (values from real runs; exact wording varies):

```text
Using port box 2: it has the open usb_a port
Table contact: force z -5.4 N (rest -1.2 N)
rj45 insertion: stop force 35 N (28 N until the plug is in an opening)
Inserted (force check): moved 13.3 mm after the first resistance, stopped at 11.1 mm, peak 35.7 N
all cables done (2 inserted)
```

Session logs are written to `log/`. Other useful commands: `scripts/cablebot.sh next` (one stage), `status`, `stop`, `reset`, `record` (rosbag of cameras, detections, TF and mission state).

### 5.4 Troubleshooting

| Symptom | Check |
| --- | --- |
| `real-run` refuses to start | The message names the failed check: D435 not in `lsusb`, Teensy path missing, YOLO runtime missing, or an operator assertion still false. |
| "No fresh, confident ... observation" although the image shows detections | CPU overload makes detections arrive too old. Close RViz (`scripts/cablebot.sh web desktop_rviz:=false`) and check the D435 is on USB 3. |
| "Robot program is not running" | Pendant must be in Remote Control. After a protective or emergency stop, clear it on the pendant, then press **Continue**. |
| Every move is slow and winding | `ros-humble-pilz-industrial-motion-planner` is not installed. |
| Gripper does not respond | Another program holds the serial port, or the Teensy dropped off USB (the node restarts itself every 3 s; check the cable). |
| "blocked after 2 rescans" at the port | The port box is outside comfortable reach. Place it roughly 0.45-0.60 m in front of the base. |
| Camera panels stay empty | Reload the page after starting a session from a terminal. |

Per-subsystem bring-up and test procedures are in [`docs/PICKUP_TESTING.md`](docs/PICKUP_TESTING.md) and [`docs/MOTION_PLANNING.md`](docs/MOTION_PLANNING.md).

## 6. Results and Demonstration

**Design goals and outcome.**

| Goal | Outcome |
| --- | --- |
| Pick a cable lying at any position and orientation | Achieved on the real robot for USB-A and RJ45. In simulation, 12 cable/box orientations all completed, with the plug direction detected within 1-8°. |
| Insert into the matching port without fixed port coordinates | Achieved: USB-A and RJ45 inserted back to back on the real robot with the box placed freely, including choosing between two boxes by plug type. |
| Detect a failed insertion instead of reporting success | Achieved for misses on the box surface. A shallow false "inserted" on an RJ45 was found and fixed by adding a 10 mm minimum depth. |
| Operate from one command with live visualisation | Achieved (`web-real`, `real-run`). |

**Measured on the real robot** (single runs read from session logs; we did not run a repeated-trial success-rate study):

| Quantity | Value |
| --- | --- |
| Commanded TCP height vs measured finger-tip gap | 30 mm commanded, 30-32 mm measured |
| Table height found by force vs model | 4.3-5.8 mm below the model, corrected automatically each grasp |
| Port position error (detection vs opening found by force search) | 1-4.5 mm |
| Seated USB-A | first press, 12.2 mm travel after first resistance, stop at 25.8 N |
| Seated RJ45 | first press, 13.3 mm travel, stop at 35.7 N |
| Port search when the first press misses | 3-22 presses, about 4 s each |
| FSR reading, plug held vs jaws empty | 713-1062 vs 2-3 (raw ADC) |
| YOLO inference (CPU) | about 0.03 s per image alone; detections 1.2-1.5 s old under full system load |

**Robustness and adaptability.** The system recovered without operator input from: a plug type mislabelled at the scan (corrected by the close-up), a cable with no recognised plug (selectable on the map), the wrong box chosen first (rescan and switch), a port approach blocked by reach (other side or other box), a missed port (force search), a stopped robot program (resend), and a Teensy USB dropout (node restart).

> **TODO (team):** add photos or GIFs of the pick, the insertion and the dashboard map with filled ports.

## 7. Discussion and Future Work

**Engineering challenges.**

- **Unnatural arm motion.** Sampling planners produced long, twisting paths and wrist flips that were unacceptable next to a table. We replaced them with a deterministic nearest IK goal restricted to one arm configuration, straight joint-space (Pilz PTP) moves, and Cartesian paths that are rejected unless they stay on their line. Joint travel per cycle dropped from about 50 rad to about 17-30 rad.
- **Vision is not accurate enough to insert blind.** Port detections were 1-4.5 mm off, with a position-dependent error that no single offset fixed (nominal robot kinematics and an unmeasured camera mount). Rather than chase calibration, we made insertion tolerant: force-classified presses, a grid search, and learning the offset within a session.
- **Force thresholds differ per plug.** An RJ45 latch flexes on the box surface and looked like a successful entry; USB-A needs less force. We added per-type stop forces, a lower force until the plug is in the opening, and a minimum depth.
- **Unmodelled hardware.** A real near-miss between the mounting plate and the table showed the collision model was wrong. The plate, camera body and gripper body were measured and added, and the insertion approach was redesigned so the tool comes from above.
- **Compute limits.** YOLO on CPU, RViz and the dashboard overloaded the PC, so detections were rejected as stale. We lightened RViz, replaced the in-browser RViz with a canvas map, and tied freshness to "image taken after the arm stopped".

**Version 2.0.**

- Proper hand-eye and UR kinematic calibration to remove the 1-4.5 mm port error and most searches.
- GPU inference, and retraining YOLO on the seven-port box and more lighting conditions.
- Detect plug keying (USB-A tongue, RJ45 latch side) so the plug is never presented upside down.
- A compliant insertion controller (UR force mode or admittance) instead of position presses with a force stop.
- A jaw-position sensor and a calibrated grip force, so that grip is verified for every plug type; the FSR alone did not always register an RJ45.
- USB-C support and unplugging.
- A repeated-trial study to report success rate and cycle time.

**What is novel or effective.** The wrist force sensor is used as a second perception stage, which turns millimetre-level vision error into a recoverable event. The mission is a pure, unit-tested state machine with identical interfaces to the real robot, a fake robot and a mock, which let most logic be verified without hardware. The dashboard combines the robot's world model with one-click human override of cable and port choice.

## 8. Contributors and Roles

> **TODO (team):** confirm names and roles; the areas below are inferred from commit history.

| Member | Primary responsibility |
| --- | --- |
| James Lu | Motion planning (MoveIt endpoint), mission state machine, system integration, simulation and testing |
| Safwan Hossain | Computer vision: YOLO dataset, training and detector node |
| Ashwin Ragupathy | Browser dashboard; _TODO: confirm_ |
| _TODO: name_ (GitHub `Galaxian07`) | Browser dashboard; _TODO: confirm_ |
| _TODO_ | Gripper mechanical design, Teensy firmware and FSR |

## 9. Repository Structure

```text
.
├── src/
│   ├── cablebot_bringup/      launch files, bringup.yaml, RViz configs, web dashboard, helper and simulation nodes
│   ├── cablebot_description/  URDF/xacro, gripper and workcell geometry, meshes
│   ├── cablebot_gripper/      Teensy serial host node and FSR-guided closing
│   ├── cablebot_interfaces/   custom msg / srv / action definitions
│   ├── cablebot_mission/      mission state machine, target selection, force-checked insertion
│   ├── cablebot_motion/       C++ MoveIt 2 motion endpoint
│   └── cablebot_perception/   YOLO detector, depth/geometry detection, pose estimator, model weights
├── firmware/                  Teensy 4.1 gripper firmware and bench-test scripts
├── gripper/                   end-effector CAD (STEP) and printable STL files
├── config/local/              real-robot configuration for our bench
├── scripts/                   cablebot.sh operator CLI, one-command run scripts, recording tools
├── tests/                     unittest suites (offline, ROS-graph, pseudo-terminal serial)
├── docs/                      testing guide, motion planning notes, dashboard notes
├── cable_connect_check/       stand-alone Ethernet link check page for a Raspberry Pi
├── system_architecture.drawio editable architecture diagram
└── AGENTS.md                  implementation status and dated progress log
```

## 10. References and Acknowledgements

- [Universal Robots ROS 2 driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver), `ur_description` and `ur_moveit_config`.
- [MoveIt 2](https://moveit.picknik.ai/humble/index.html), including the Pilz industrial motion planner and OMPL.
- [Intel RealSense ROS wrapper](https://github.com/IntelRealSense/realsense-ros) and librealsense.
- [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) and PyTorch; OpenCV and NumPy.
- [rosbridge_suite](https://github.com/RobotWebTools/rosbridge_suite), [roslibjs](https://github.com/RobotWebTools/roslibjs) (vendored, BSD) and [web_video_server](https://github.com/RobotWebTools/web_video_server).
- [PJRC Teensy 4.1](https://www.pjrc.com/store/teensy41.html), ArduinoJson, and the Adafruit [FSR guide](https://learn.adafruit.com/force-sensitive-resistor-fsr/using-an-fsr).
- Table mesh and reference safety-box dimensions from [jacobRaw/MTRN4231_burger_bot](https://github.com/jacobRaw/MTRN4231_burger_bot) (table CAD by Riley Hackett, visualisation by Reynold Chu); see [`THIRD_PARTY.md`](src/cablebot_description/THIRD_PARTY.md).
- MTRN4231 supplied UR5e setup scripts, used as the reference for the real-robot connection.
- AI coding assistants (Claude Code) were used for parts of the implementation and documentation.
- Thanks to the MTRN4231 teaching staff and lab demonstrators for their guidance and lab access.
