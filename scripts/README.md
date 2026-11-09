# Running Cablebot with `cablebot.sh`

Run these examples from the **repository root** on **Ubuntu 22.04 / ROS 2 Humble**.
Each launch runs in the foreground: keep its terminal open and send commands from
another terminal. Choose one bringup at a time; stop it before starting another
robot driver, mission, camera owner or gripper serial owner in the same ROS domain.

## Build once, then choose a mode

In a clean terminal, before sourcing an older workspace overlay:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
scripts/cablebot.sh help
```

`cablebot.sh` sources Humble and this workspace automatically. Run
`source scripts/env.sh` in every additional terminal that uses `ros2` directly.

| Command | What it starts | Does it submit motion? |
| --- | --- | --- |
| `sim-run` | Fake UR5e, RViz, rendered D435, geometric perception, mock gripper and mission | Automatically runs the complete simulated mission |
| `sim-mission` | Same complete simulation | Waits for `next` or `run` |
| `sim` | Fake UR5e, MoveIt, scene and RViz; cameras/perception/mission/gripper disabled | Plan-only by default |
| `mock` | Synthetic observations/motion services, mock gripper and mission | Waits for commands; does not plan or animate a MoveIt robot |
| `pickup` | Configurable robot, D435, perception, gripper and mission | No goal submitted; plan-only by default |
| `capture` | Configurable robot state, D435, perception, mission and RViz | Forces execution off and disables gripper |
| `real-run` | Stack selected by a required local configuration | Enables execution; asks twice, then runs the remaining mission automatically |

Simulation uses synthetic observations and a mock gripper. It does not establish
physical camera, FSR, grip or insertion performance.

## Run the complete simulator

One command starts everything and runs the full mission:

```bash
scripts/cablebot.sh sim-run
```

RViz and the launch remain open after completion. Press **Ctrl+C** in the launch
terminal to stop. To run headlessly and shut down after the mission:

```bash
scripts/cablebot.sh sim-run --exit launch_rviz:=false
```

To change the rendered scene or connector type:

```bash
scripts/cablebot.sh sim-run \
  sim_scene:=0.30,0.20,45,0.50,0.30,60 sim_cable_type:=rj45
```

`sim_scene` is `cable_x,cable_y,plug_yaw,box_x,box_y,box_yaw`: positions in metres
in `base_link`, angles in degrees. Full simulation defaults to geometric
perception because the rendered images are not the YOLO training distribution.

## Run the mission one step at a time

Terminal 1:

```bash
scripts/cablebot.sh sim-mission
```

Terminal 2 — issue one command, inspect its result, then repeat:

```bash
scripts/cablebot.sh next
```

Terminal 3 — leave the status display running:

```bash
scripts/cablebot.sh status
```

The stage order is:

```text
home → scan_workspace → move_cable → observe_depth → open_gripper → approach
→ close_gripper → lift → move_fixture → observe_ports → move_insert
→ pre_insert → insert → release → retreat → return_home
```

Other mission commands, from Terminal 2:

```bash
scripts/cablebot.sh run     # complete all remaining stages automatically
scripts/cablebot.sh stop    # request motion stop and gripper stop/cancellation
scripts/cablebot.sh reset   # after inspecting state; restart at the first stage
```

Reset does not move the robot, release a cable or remove the held-object collision
model. In FSR control mode it also rearms the gripper and requires fresh healthy
telemetry. A failed stage remains failed until reset. The same stepping commands
work with a properly configured real `pickup` launch.

For sequencing tests without MoveIt/RViz, use `scripts/cablebot.sh mock` instead
of `sim-mission`, then use the same `next`, `run`, `status`, `stop` and `reset` commands.

## Plan and execute individual simulated paths

Terminal 1 — planning only:

```bash
scripts/cablebot.sh sim
```

Terminal 2:

```bash
scripts/cablebot.sh home                 # preview the named home target
scripts/cablebot.sh plan 0.40 0.10 0.35  # preview a TCP target in base_link
scripts/cablebot.sh demo                 # plan the representative Gateway 2 path
```

To execute on **fake hardware**, stop Terminal 1 and relaunch it with:

```bash
scripts/cablebot.sh sim execute:=true scene_ready:=true velocity_scale:=0.1
```

Then send individual requests from Terminal 2:

```bash
scripts/cablebot.sh home-move
scripts/cablebot.sh move 0.40 0.10 0.35
scripts/cablebot.sh linear 0.40 0.10 0.32
scripts/cablebot.sh demo -p execute:=true -p confirm:=true
```

`move` plans a free-space path; `linear` requires a complete checked Cartesian
path. XYZ is in metres in `base_link`, and these helpers retain the current tool
orientation. `confirm:=true` pauses the representative path for inspection.
Its default `use_gripper=false` leaves gripper actuation out of that path demo.

```bash
scripts/cablebot.sh motion-stop
scripts/cablebot.sh motion-rearm  # after confirming stationary state
```

## Connect the real UR5e in plan-only mode

Use your actual robot IP and calibration file. The example course IP below is
`192.168.0.100`. A nominal kinematics file is suitable for initial display only;
accurate pickup requires robot-extracted calibration and measured deployment TF.

```bash
scripts/cablebot.sh pickup \
  robot_mode:=real robot_ip:=192.168.0.100 \
  robot_calibration:="$PWD/config/local/ur5e_calibration.yaml" \
  execute:=false scene_ready:=false \
  launch_d435:=false launch_perception:=false \
  launch_gripper:=false launch_mission:=false
```

In another terminal, verify live state and preview plans:

```bash
source scripts/env.sh
ros2 topic hz /joint_states
# Ctrl+C after checking reception:
ros2 control list_controllers
scripts/cablebot.sh home
```

For commanded motion, the robot needs the External Control program running on the
pendant. Alternatively, explicitly launch with `headless_mode:=true` and use the
pendant's Remote Control mode. See the [real-robot procedure](../docs/MOTION_PLANNING.md).

Dashboard helpers require the driver to be running; use Remote Control for the
terminal-control workflow:

| Command | Purpose |
| --- | --- |
| `scripts/cablebot.sh robot-status` | Read remote-control, robot, safety and program status |
| `scripts/cablebot.sh robot-on` | Request power-on and brake release |
| `scripts/cablebot.sh robot-off` | Request power-off |
| `scripts/cablebot.sh robot-program` | Resend the headless driver program |
| `scripts/cablebot.sh robot-unlock` | After resolving the cause, clear a protective stop and resend the program |

## Configure the complete real stack: D435, YOLO and FSR

Create a fresh local copy, preserving any older configuration:

```bash
mkdir -p config/local
cp -n src/cablebot_bringup/config/bringup.yaml config/local/bringup.current.yaml
```

Edit that file's existing sections. Old webcam keys such as `webcam_device` and
`launch_webcam` are rejected by current bringup.

| YAML section | Deployment settings |
| --- | --- |
| `bringup.ros__parameters` | `robot_mode: real`, actual `robot_ip`, `robot_calibration`, `tcp_link: gripper_tcp`, `gripper_mode: serial`, correct `gripper_serial` |
| `bringup.ros__parameters` | Optional `perception_backend: yolo`; `geometric` remains available |
| `mission_controller.ros__parameters` | `gripper_interface: control` for the FSR service |
| `gripper_controller.ros__parameters` | After bench setup: `command_enabled: true`, `use_fsr: true`, `require_force_contact: true`, measured `open_angle_deg` / `close_angle_deg` |
| `cable_pose_estimator.ros__parameters` | `yolo_python` if a separate Python 3.10 worker environment is needed; measured scene/perception settings |

Relative calibration filenames resolve beside the YAML. The FSR firmware ships
with actuation disabled and its contact threshold unset. Complete the
[firmware/FSR bench setup](../firmware/teensy_gripper/README.md) first. Validate
the TCP, camera transform, fixture and collision geometry, held-plug dimensions
and grasp orientation before asserting `pickup_orientation_calibrated`,
`payload_geometry_configured` or `scene_ready`. Reference table/wall objects are
fake-mode defaults; enable `simulation_scene:=true` on the real robot only after
checking them against the bench.

First launch the complete stack with execution disabled:

```bash
scripts/cablebot.sh pickup \
  bringup_config:="$PWD/config/local/bringup.current.yaml" \
  perception_backend:=yolo execute:=false scene_ready:=false
```

This starts the configured robot, D435, YOLO perception, gripper host, mission and
RViz, without submitting a goal. Inspect the camera/debug images and FSR readings.
The model still has rotation weaknesses; an orange debug box means a 2D detection
without an accepted geometric pose. Calibration and physical grip/insertion
performance remain to be validated.

After validating the deployment settings, stop that launch and start manual real
execution at low speed, with the pendant speed slider low and an operator at the e-stop:

```bash
scripts/cablebot.sh pickup \
  bringup_config:="$PWD/config/local/bringup.current.yaml" \
  perception_backend:=yolo execute:=true scene_ready:=true velocity_scale:=0.1
```

In another terminal, inspect telemetry, rearm, then step:

```bash
scripts/cablebot.sh gripper-telemetry
# Ctrl+C after inspecting readings:
scripts/cablebot.sh gripper-rearm
scripts/cablebot.sh next  # home
scripts/cablebot.sh next  # scan workspace
# Continue one next at a time after inspecting each result.
```

Insertion is position-only; FSR measures jaw contact, not insertion force or
seating. Follow the incremental [pickup testing guide](../docs/PICKUP_TESTING.md)
before progressing through the insertion stages.

Once manual trials are established, the automatic wrapper is:

```bash
scripts/cablebot.sh real-run \
  bringup_config:="$PWD/config/local/bringup.current.yaml" \
  perception_backend:=yolo velocity_scale:=0.1
```

`real-run` requires the calibration/payload assertions and devices, requests
`execute:=true scene_ready:=true`, waits for the robot program and asks for `RUN`
before home and again after scanning. Inspect/rearm the FSR gripper in another
terminal before the second confirmation. The remaining pickup/insertion cycle
then runs without stage pauses. Do not run this alongside an existing `pickup`.
Add `--exit` to shut the stack down when the mission ends. Wrapper logs are
written to `log/sim_run_*.log` or `log/real_run_*.log`.

## Camera and perception by themselves

With the robot model/TF already running and other camera/perception owners stopped:

```bash
# Camera terminal:
scripts/cablebot.sh realsense
```

```bash
# Perception terminal; choose one backend:
scripts/cablebot.sh depth -p detection_backend:=yolo
# Or: scripts/cablebot.sh depth -p detection_backend:=geometric
```

Perception needs aligned colour/depth, intrinsics and camera-to-base TF at each
image timestamp. The camera alone does not supply robot-to-camera registration.
For a separate worker environment, pass its absolute Python 3.10 interpreter path
using `-p yolo_python:=/absolute/path/to/venv/bin/python`. Worker dependency setup is
in the [perception guide](../docs/PICKUP_TESTING.md#yolo26-connectorport-classification).

To inspect data in additional terminals:

```bash
source scripts/env.sh
ros2 run rqt_image_view rqt_image_view /depth/debug_image
# Other terminals, one command per terminal:
ros2 topic echo /cable_pose
ros2 topic echo /port_box_pose
ros2 topic echo /port_pose
```

## Capture and record a stationary observation session

Terminal 1:

```bash
scripts/cablebot.sh capture \
  bringup_config:="$PWD/config/local/bringup.current.yaml" \
  perception_backend:=yolo
```

Capture respects the configured real/fake robot mode, forces execution and scene
readiness off, disables the gripper and submits no goal. Fake robot TF is synthetic;
use a correctly configured real robot for physical joint-state TF.

Terminal 2 — choose a new output directory:

```bash
scripts/cablebot.sh record "$PWD/recordings/observation_01"
```

The recorder requires nonempty D435 colour and aligned-depth streams before
creating the SQLite bag; it does not start the camera. Stop the recorder with
Ctrl+C and let it finalise before stopping acquisition. Check the result:

```bash
source scripts/env.sh
ros2 bag info recordings/observation_01
```

For playback, stop live publishers in that ROS domain first:

```bash
source scripts/env.sh
ros2 bag play recordings/observation_01
```

## Gripper by itself

Mock action server, with no Teensy:

```bash
scripts/cablebot.sh gripper-mock
```

Another terminal:

```bash
scripts/cablebot.sh grip 0.04 10.0
scripts/cablebot.sh grip 0.00 10.0
```

`grip WIDTH EFFORT` uses the measured-width action contract (width in metres).
The FSR firmware rejects that action's `MOVE` protocol; use its high-level service.
Do not start a second gripper server alongside `mock`, `sim-mission` or `pickup`.

### ROS serial bench test

Only the gripper host is needed; the robot driver and mission can stay stopped.
Stop other programs using the Teensy's serial port, including Serial Monitor.
Flash matching firmware first: the repository has `ACTUATION_ENABLED=false`,
so REARM/motion will be refused until the servo mapping/travel is configured and
actuation is explicitly enabled. Set measured safe `open_angle_deg` and
`close_angle_deg` values before sending OPEN/CLOSE; the 180/0-degree defaults are
nominal command values, not measured travel.

Terminal 1 — standalone ROS serial host for initial bench testing:

```bash
source scripts/env.sh
scripts/cablebot.sh gripper-serial \
  -p serial_device:=/dev/ttyACM0 \
  -p use_fsr:=true \
  -p command_enabled:=true \
  -p require_force_contact:=false
```

Pass your measured angles as additional `-p open_angle_deg:=VALUE` and
`-p close_angle_deg:=VALUE` parameters. Alternatively, start the same host using
the configuration prepared above, which must already contain those measured
angles and enabled FSR command settings:

```bash
scripts/cablebot.sh gripper-serial \
  --params-file "$PWD/config/local/bringup.current.yaml" \
  -p serial_device:=/dev/ttyACM0
```

Choose one host launch. Replace the serial device with your actual device.
Terminal 2 — inspect `force_raw_adc`, `force_voltage_v`, `valid` and `fault`, then
send commands one at a time after inspecting each result:

```bash
scripts/cablebot.sh gripper-telemetry
# Ctrl+C after inspecting readings:
scripts/cablebot.sh gripper-rearm
scripts/cablebot.sh gripper-open
scripts/cablebot.sh gripper-close
scripts/cablebot.sh gripper-home
scripts/cablebot.sh gripper-stop
```

Mode selection does not arm the servo. HOME is a commanded reference, not measured
homing; FSR contact is not verified cable retention. Firmware detaches PWM on
completion/contact. The [bench guide](../firmware/teensy_gripper/README.md) covers
sensor-only, servo-only and combined trials.

### Direct ROS service commands

The helpers above call these services. In a sourced terminal, send one command
at a time:

```bash
source scripts/env.sh
ros2 service call /gripper/rearm std_srvs/srv/Trigger '{}'
ros2 service call /gripper/control cablebot_interfaces/srv/GripperControl '{command: OPEN}'
ros2 service call /gripper/control cablebot_interfaces/srv/GripperControl '{command: CLOSE}'
ros2 service call /gripper/control cablebot_interfaces/srv/GripperControl '{command: HOME}'
ros2 service call /gripper/stop std_srvs/srv/Trigger '{}'
```

The direct telemetry command is:

```bash
source scripts/env.sh
ros2 topic echo /gripper/telemetry
```

STOP latches the firmware; inspect the mechanism and REARM before another motion.
Service success for STOP means the host sent the request, not a confirmed physical stop.

### Enable contact-checked CLOSE after calibration

For initial timed bench commands with the firmware detector disabled, use
`require_force_contact:=false`. Completion then means only that the command
window ended. If the firmware detector is enabled, its CLOSE monitoring still
applies even when the host does not require contact.

After measuring the mounted FSR threshold, set `CONTACT_THRESHOLD_ADC` and
`FORCE_CONTACT_ENABLED=true` in the firmware and reflash. Stop Terminal 1 and
restart its launch with:

```text
-p require_force_contact:=true
```

Inspect telemetry, REARM, then CLOSE. A successful contact-checked response must
contain `contact_checked: true` and `force_contact_detected: true`; an unchecked
or unsuccessful CLOSE is rejected. Keep `use_fsr:=true` for this test. Use the
OPEN/CLOSE service for this firmware; `grip WIDTH` belongs to the separate
measured-width action protocol and is rejected by the FSR sketch.

## Mission or motion endpoints with an externally started stack

If camera, perception, gripper and motion servers are already running separately,
start only the mission:

```bash
scripts/cablebot.sh mission \
  pickup_config:="$PWD/config/local/bringup.current.yaml"
```

This standalone launch keeps its own `pickup_orientation_calibrated:=false` and
`tcp_z_offset:=0.0` overrides. After measuring them, pass those launch arguments
explicitly; the mission will otherwise refuse the approach stage.

If MoveIt was started externally and no Cablebot motion endpoint is running,
start it with the same expanded robot/SRDF/kinematics files:

```bash
scripts/cablebot.sh motion \
  urdf:=/absolute/path/to/expanded_robot.urdf \
  srdf:=/absolute/path/to/expanded_robot.srdf \
  kinematics:=/absolute/path/to/kinematics.yaml \
  tcp_link:=gripper_tcp
```

This is plan-only by default. Keep its model/controller/scene consistent with
MoveIt; see [motion planning](../docs/MOTION_PLANNING.md) before enabling execution.

## Arguments and helper files

- Launch shortcuts take `name:=value`, for example `launch_rviz:=false`,
  `perception_backend:=yolo` or `bringup_config:="$PWD/config/local/bringup.current.yaml"`.
- `depth`, `gripper-serial`, `gripper-mock` and `demo` already insert `--ros-args`;
  pass node parameters as `-p name:=value` and files as `--params-file PATH`.
- `record` takes the output directory first, then optional `ros2 bag record` options.
- `env.sh` sources the supported environment; `run_mission.sh` implements the two
  automatic wrappers; `record_session.sh` and `check_camera_streams.py` implement
  recording/preflight; `make_sim_rviz.py` regenerates the RViz configuration.

Use `scripts/cablebot.sh help` for the command list. The
[pickup testing guide](../docs/PICKUP_TESTING.md) is the detailed calibration,
incremental validation and troubleshooting reference.
