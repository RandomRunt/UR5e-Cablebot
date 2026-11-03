# Pickup and transfer: incremental testing

> Gateway 2 motion planning, gripper/PC model, RViz and the real UR5e path test: see [MOTION_PLANNING.md](MOTION_PLANNING.md).

The mission now continues past the fixture staging waypoint: it rotates the TCP, inserts into the URDF port, releases and returns home (see [MOTION_PLANNING.md](MOTION_PLANNING.md) section 1b). The incremental pickup tests below still apply to its first stages. Test one labelled cable on a stationary table at a time.

See the [editable system diagram](../system_architecture.drawio) and
[PNG preview](../system_architecture.drawio.png) for package/node and interface details.

There are three independent boundaries:

```text
webcam -> cablebot_perception -> /workspace_waypoints ---+
D435   -> cablebot_perception -> /cable_pose -----------+-> cablebot_mission
                                                          | /motion/move
                                                          v
                                                    cablebot_motion -> MoveIt -> UR
                                                          | /gripper_command
                                                    cablebot_gripper -> Teensy
```

`cablebot_mission` sequences the experiment. `cablebot_motion/motion_controller` owns planning/execution and the held-connector collision proxy. This prototype uses direct motion/gripper endpoints to keep each test decoupled; `/manipulate_cable` remains a reserved future interface; its old controller scaffold and the unused verification package were removed. This experiment does not insert anything.

## Package migration (2026-10-24)

The workspace now has seven packages: `cablebot_description`, `cablebot_interfaces`, `cablebot_perception`,
`cablebot_mission`, `cablebot_motion`, `cablebot_gripper` and `cablebot_bringup`.
Both perception nodes share a package but remain independent processes. Node
names, topics, service/action names and YAML parameter sections are unchanged.
The webcam shortcut now uses upstream V4L2, matching integrated bringup; the old
`-p device:=...` spelling is translated to `video_device:=...`. Other forwarded
parameters must be V4L2 parameters; the removed OpenCV driver's `frame` parameter
is not supported. Stop the integrated webcam before starting the standalone one.

For an existing checkout, move generated `build/`, `install/` and `log/` outside
this workspace, open a clean Humble terminal and rebuild. Do not source the old
overlay during this build. This prevents obsolete package indexes from shadowing
the new layout. Local node-parameter YAML files remain compatible.

D435 port identification is planned in `cablebot_perception/port_detector.py`;
it is not implemented or consumed by the current mission. The old full
manipulation/UI/verification/static-frame nodes and empty deployment packages
were removed. A populated `cablebot_description` package now supplies fake-mode
table visuals, reference collision boxes and an optional tool stub. Fixed camera/fixture TF still requires measured registration;
use upstream TF publishers or the robot model rather than placeholder transforms.

## 1. Build and environment

From the repository root:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
```

Only **Ubuntu 22.04 LTS with ROS 2 Humble** is supported. The shell entrypoints reject other operating systems or sourced ROS distributions. The scripts source Humble and this workspace automatically. `PYTHONNOUSERSITE=1` avoids the local NumPy/setuptools conflicts found on the development machine. Required ROS dependencies are declared in package manifests; use the team's normal dependency installation workflow, for example:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Camera tests use `cv_bridge`, OpenCV and `message_filters`. The D435 hardware additionally needs the upstream `realsense2_camera` package. Firmware uses ArduinoJson 7. No model weights are needed for the marker baseline.

### Integrated mission, RViz and two real cameras

Install the Humble `v4l2_camera`, UR driver/MoveIt configuration and
`realsense2_camera` dependencies, then build the workspace. The D435 ROS driver
uses librealsense; do not run a second acquisition process on either camera.

```bash
source scripts/env.sh
ros2 launch cablebot_bringup pickup.launch.py webcam_device:=/dev/video0
# Equivalent CLI (additional launch arguments are forwarded):
# scripts/cablebot.sh pickup webcam_device:=/dev/video0
```

### Connect the physical UR5e (initially plan-only)

Stop existing fake/real driver and MoveIt instances first. Connect the PC and robot
on the configured network. Install/configure the External Control URCap with the
PC's reachable IP and create its External Control program on the pendant, following
the [UR driver setup](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/installation/robot_setup.html).

Extract the factory calibration if you do not already have it (replace the IP):

```bash
mkdir -p config/local
ros2 launch ur_calibration calibration_correction.launch.py \
  robot_ip:=192.168.0.10 target_filename:="$PWD/config/local/ur5e_calibration.yaml"
```

The course `~/4231SuppliedCode-main/4231_scripts/setupRealur5e.sh` omits
`kinematics_params_file` and therefore uses the installed driver's nominal UR5e
kinematics. The local `config/local/ur5e_calibration.yaml` currently copies those
nominal values and is explicitly labelled as not extracted factory calibration.
This permits the same nominal model for initial state display; the filename and
upstream hash do not establish a match to this arm. Replace it with extracted
calibration before accurate TCP positioning or pickup; do not treat a driver
calibration mismatch warning as resolved by this copy.

Start the integrated stack with explicit real hardware selection:

```bash
scripts/cablebot.sh pickup robot_mode:=real robot_ip:=192.168.0.10 \
  robot_calibration:="$PWD/config/local/ur5e_calibration.yaml"
```

The example IP is not a deployment value. `robot_mode: real`, `robot_ip`, and
`robot_calibration` can also be set in the central YAML; relative calibration
paths resolve beside that YAML. Real mode refuses missing IP/calibration.
The driver and MoveIt/RViz use the same extracted kinematics. It selects
`scaled_joint_trajectory_controller`, but leaves that controller inactive and
MoveIt trajectory execution disabled with the default `execute:=false`.
No goal is submitted. Confirm `/joint_states` and RViz reflect the physical arm:

```bash
ros2 topic hz /joint_states
ros2 control list_controllers
```

The supplied model is still an empty arm using `tool0`. Before pickup, supply the
measured tool, scene, camera registration and payload configuration described in
section 6. Explicit `execute:=true scene_ready:=true` activates the real trajectory
controller and permits MoveIt execution (including RViz); it is not needed just
to display the physical robot. Normal External Control program operation is
required for commanded motion; headless control is disabled. Hardware connection
and execution have not been validated by the launch-construction tests.
`capture` respects `robot_mode` from the configuration or CLI, while forcing execution off.

### Central configuration

Edit `src/cablebot_bringup/config/bringup.yaml` for the default settings, or keep
machine-specific settings in a local copy:

```bash
mkdir -p config/local
cp src/cablebot_bringup/config/bringup.yaml config/local/bringup.yaml
# Edit config/local/bringup.yaml, then:
scripts/cablebot.sh pickup bringup_config:="$PWD/config/local/bringup.yaml"
```

This one YAML holds device paths/serial numbers, camera resolution, launch
switches, execution/calibration assertions, and per-node perception, mission,
motion and gripper parameters. Settings under `bringup.ros__parameters` become
launch defaults. Other node sections are loaded as ROS parameters. The gripper
mode defaults to `disabled`; `mock` remains an explicit synthetic choice.
All calibration and scene checks still apply.

Command-line arguments override the central settings, for example
`webcam_device:=/dev/video4`. Relative `webcam_calibration` and `pickup_config`
paths in the YAML resolve from the YAML's directory; command-line paths should
be absolute. An empty `pickup_config` uses the node sections in this same YAML;
a nonempty value selects a separate node-parameter file instead. Changes take
effect on the next launch. Child launches run independently keep their own
defaults; use the parent for the central configuration.

Use `/dev/v4l/by-id/...` for stable webcam selection and `/dev/serial/by-id/...`
for the Teensy where available. Quote the D435 serial string, e.g.
`d435_serial: '_123456789'`. The D435 is selected by serial, not a tty path.
The D435's default streams need a USB 3 link. Check it with `lsusb -t | grep uvcvideo`: it
should show 5000M. On a 480M (USB 2) link, for example a VM USB 2 controller, frames time out
("Frames didn't arrive within 5 seconds"). Set `d435_color_profile: '640,480,15'` and
`d435_depth_profile: '480,270,15'` until the camera is on USB 3.
The simulation shell shortcut uses the central webcam setting unless
`WEBCAM_DEV` is explicitly set.

The parent includes these independently runnable child launch files in
`cablebot_bringup`:

| Child launch | Starts |
| --- | --- |
| `robot_sim.launch.py` | UR5e fake driver, MoveIt, Cablebot motion endpoint and RViz |
| `webcam.launch.py` | `v4l2_camera_node` in `/webcam`, publishing `/webcam/image_raw` |
| `d435.launch.py` | Upstream `realsense2_camera/rs_launch.py`, RGB and depth aligned to colour |
| `perception.launch.py` | Webcam waypoint detector and RGB-D connector detector |
| `gripper.launch.py` | Gripper endpoint, disabled by default |
| `mission.launch.py mock:=false` | Mission controller without synthetic observations/motion |

RViz opens by default (`launch_rviz:=true`); use `launch_rviz:=false` to disable it.
The UR driver’s separate RViz is disabled within a scoped launch group.
RViz opens the installed `cablebot_sim.rviz` automatically, showing the MoveIt
robot, `/webcam/image_raw` and `/camera/camera/color/image_raw`. Both perception
nodes consume the same camera feeds displayed in RViz. The webcam detector uses
sensor-data QoS, accepting best-effort and reliable camera publishers. The mission consumes their
`/workspace_waypoints` and `/cable_pose` outputs and sends moves through the
Cablebot endpoint to MoveIt. It does not consume images from RViz itself.
RealSense uses `camera_namespace:=camera camera_name:=camera` to fix the topic
prefix, with `align_depth.enable:=true` and `enable_sync:=true`.
See the [RealSense wrapper documentation](https://github.com/realsenseai/realsense-ros)
for those upstream camera options.

The fake driver and MoveIt both select `joint_trajectory_controller`; all nodes
use wall time. MoveIt, RViz and the motion endpoint share expanded URDF/SRDF and
kinematics. Fake mode also shares the reference-table Xacro with the driver, starts at
the motion home pose and loads the table plus four safety boxes into MoveIt. The
end effector remains `tool0` unless the optional uncalibrated stub is enabled;
there is no measured gripper TCP or camera mount. The integrated robot launch defaults to fake hardware. See the real-robot connection below.
For a custom gripper model, use section 6 and set
`launch_robot:=false` to run cameras and mission alongside your deployment stack.

No task is submitted automatically. Execution remains disabled, scene readiness
and pickup orientation remain unasserted, and the gripper is disabled. A mission
move requests execution and will fail at the motion gate with these defaults.
For an empty-arm **plan-only** check:

```bash
scripts/cablebot.sh plan 0.40 0.10 0.35
```

For measured perception configuration:

```bash
scripts/cablebot.sh pickup \
  webcam_device:=/dev/video2 webcam_width:=640 webcam_height:=480 \
  webcam_calibration:="$PWD/config/local/webcam_table.json" \
  pickup_config:="$PWD/config/local/pickup.yaml"
```

`pickup_config` is an optional ROS parameter YAML for `motion_controller`,
`mission_controller`, `port_locator`, `cable_pose_estimator` and
`gripper_controller`. Start with the
example in section 6; add per-node sections for waypoint height, fixture offset,
tool orientation and other measured settings. Explicit launch arguments override
the YAML for execution/scene gates, TCP link, webcam calibration and mission
orientation assertion/TCP Z offset. Select `gripper_mode:=mock` explicitly for a
synthetic gripper or `gripper_mode:=serial gripper_serial:=/dev/ttyACM0` for the
implemented Teensy host interface. Firmware limitations still apply.

After checking paths and the scene, `execute:=true scene_ready:=true` permits
fake-arm execution. This does not supply camera extrinsics, calibrated pickup
orientation or payload geometry. The full mission cycle still requires the
calibrations and held-object configuration described below, plus a suitable
robot/gripper model. No identity camera transform or synthetic observation is
created. Without table calibration only webcam pixels are available; without
measured D435-to-base TF the mission's depth stage fails.

Use `scripts/cablebot.sh status` and `next` in another sourced terminal for manual
stepping. A failure requires reset. Disable groups with `launch_robot:=false`,
`launch_webcam:=false`, `launch_d435:=false`, `launch_perception:=false`,
`launch_gripper:=false` or `launch_mission:=false`; `launch_rviz:=false` supports
headless robot tests. `d435_serial:=_SERIAL_NUMBER` selects a specific D435 using
the upstream serial-number string convention. Stop duplicate servers before
switching between mock and integrated launches. Ctrl-C stops the parent launch.

### Simulation table and workspace boundaries

For hardware-free planning with the table, boundaries and RViz, from the repository root:

```bash
scripts/cablebot.sh sim
# Another terminal:
scripts/cablebot.sh plan 0.40 0.10 0.35
```

`sim` overrides local launch defaults with fake hardware and disabled cameras,
perception, mission and gripper; it rejects attempts to enable these physical
subsystems. Plan-only is the default. Stop it before changing variants:

```bash
scripts/cablebot.sh sim end_effector_stub:=true tcp_link:=gripper_tcp
# Or fake execution (inspect the simulated scene first):
scripts/cablebot.sh sim execute:=true scene_ready:=true
# Or restore upstream scene/startup:
scripts/cablebot.sh sim simulation_scene:=false
```

Use `launch_rviz:=false` for headless operation. The `pickup` entrypoint still
supports independently configured real/fake integrated setups.


The [description package](../src/cablebot_description/README.md) includes the
reference Burger Bot table mesh and exact back/side/front/ceiling box parameters.
`simulation_scene:=auto` enables them in fake mode only; real mode may opt in with
`simulation_scene:=true` once the boxes are checked against the bench.
`simulation_scene:=false` restores the upstream model/startup. The default
`end_effector:=gripper` (CAD housing, placeholder jaw envelope/TCP) and
`workcell:=true` (PC/backplate objects, port/cable frames) apply in both modes;
see [MOTION_PLANNING.md](MOTION_PLANNING.md). `end_effector:=stub` (orange
placeholder) is rejected in real mode.

The `simulation_scene` node waits for `/apply_planning_scene` and adds only its
named collision objects (five reference boxes and/or `pc_case`, `backplate`). It does not remove other world/payload objects.
Wait for its acceptance log before planning. `/motion/move` checks that required
objects exist; removal causes planning/execution rejection. Restart bringup after
a MoveIt restart. Loading geometry does not set `scene_ready` or enable execution.
The objects are simulation planning boundaries, not certified safety functions or
measurements of the actual Cablebot setup. Use the README's at-home instructions
for a camera-free launch with RViz.

## 2. First test: no hardware

Terminal 1:

```bash
scripts/cablebot.sh mock
```

Terminal 2:

```bash
scripts/cablebot.sh status
```

Terminal 3: run **one** command at a time and inspect its result:

```bash
scripts/cablebot.sh next  # 1: freeze fresh webcam waypoints
scripts/cablebot.sh next  # 2: move to cable staging waypoint
scripts/cablebot.sh next  # 3: accept fresh depth observation taken after arrival
scripts/cablebot.sh next  # 4: open gripper
scripts/cablebot.sh next  # 5: plan to pregrasp, then Cartesian descent
scripts/cablebot.sh next  # 6: close, confirm object contact, attach collision proxy
scripts/cablebot.sh next  # 7: Cartesian lift, return to cable staging waypoint
scripts/cablebot.sh next  # 8: collision-aware travel to fixture staging waypoint
```

Mock results are explicitly labelled. They test wiring and sequencing, not computer vision, reachability, collisions, grip mechanics or real motion. `next` waits for completion, advances only on success, and rejects overlapping requests. A failed step latches the mission as failed; it does not automatically retry a potentially completed physical operation.

To run the remaining stages automatically:

```bash
scripts/cablebot.sh run
```

To stop/reset:

```bash
scripts/cablebot.sh stop   # request motion stop and active gripper cancellation
scripts/cablebot.sh reset  # reset sequence only, after the active call finishes
```

Stop is a software request, not confirmation of a physical stop. Reset waits for the stop-request acknowledgement and rearms the motion stop latch, if available. It does not move the arm, open the jaws or remove an attached collision object. Inspect actual state before restarting. After physically placing/releasing the cable, remove its held proxy explicitly (and update the world scene as needed):

```bash
source scripts/env.sh
ros2 service call /motion/held_connector std_srvs/srv/SetBool '{data: false}'
```

Do not detach the proxy while the cable remains held. Observations have a freshness limit; execution calls have timeouts. After a timeout the physical result can be unknown, so the mission stops rather than proceeding.

The underlying interfaces, useful without the wrapper, are:

```bash
ros2 service call /mission/next std_srvs/srv/Trigger '{}'
ros2 service call /mission/reset std_srvs/srv/Trigger '{}'
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
ros2 action send_goal /execute_task cablebot_interfaces/action/ExecuteTask \
  '{cable_ids: [], port_ids: []}' --feedback
```

The current action accepts empty ID arrays only: it handles the single visible cable/fixture pair, not ID-based multi-cable missions.

## 3. Webcam CV by itself

Place a **blue or yellow marker on the connector housing at the intended gripping spot**, and a **red marker on the fixture reference point**. Present only one cable. The algorithm finds the largest coloured region; avoid similarly coloured objects in view. Markers identify labelled objects, not bare cable geometry.

Start acquisition and detection in separate terminals:

```bash
scripts/cablebot.sh webcam -p device:=/dev/video0
scripts/cablebot.sh workspace
```

Inspect pixels and annotated images:

```bash
source scripts/env.sh
ros2 topic echo /webcam/detections
ros2 run rqt_image_view rqt_image_view /webcam/debug_image
```

Without calibration, pixel/debug outputs work but **no robot waypoints are published**.

### Calibrate the table plane

Measure four table-plane XY points in `base_link`, in metres. The points must surround the working region. Stop webcam acquisition, then click those four points in matching perimeter order:

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/calibrate_webcam.py \
  --device /dev/video0 \
  --xy '0.25,-0.25;0.65,-0.25;0.65,0.25;0.25,0.25' \
  --output config/local/webcam_table.json
```

The coordinates above are an example, **not your measured calibration**. Alternatively use `--image /path/to/saved_webcam_frame.png`. Press Enter after four clicks; Esc cancels.

Restart acquisition, then detection with the absolute calibration path:

```bash
scripts/cablebot.sh workspace \
  -p calibration_file:="$PWD/config/local/webcam_table.json" \
  -p waypoint_z:=0.35 \
  -p fixture_offset:='[0.0, -0.15]'
```

`waypoint_z` is an absolute base-frame staging height, not table-relative. `fixture_offset` is base-frame XY from the red reference marker to the desired fixture standoff. Set both for your geometry. Both waypoints use a fixed downward tool quaternion `[1,0,0,0]`; adjust `tool_quaternion` to your TCP convention.

This homography is a coarse table-plane calibration, not full camera intrinsic/extrinsic calibration. It assumes a stationary camera and modest lens distortion; markers must lie near the measured plane. A marker high on the fixture causes parallax: use a table-plane reference associated with the fixture instead. The node rejects points outside the calibrated quadrilateral or images with a different resolution. Independently check additional measured points before robot motion and recalibrate after moving the camera or changing image geometry.

```bash
source scripts/env.sh
ros2 topic echo /workspace_waypoints
```

## 4. D435 CV by itself

Terminal 1:

```bash
scripts/cablebot.sh realsense
```

Terminal 2:

```bash
scripts/cablebot.sh depth
```

Terminal 3:

```bash
source scripts/env.sh
ros2 topic echo /cable_pose
ros2 run rqt_image_view rqt_image_view /depth/debug_image
```

The baseline classifies **blue label = `usb_a`**, **yellow label = `rj45`**. It uses median valid depth inside the marker and colour camera intrinsics to deproject the marker centre. RGB/depth frames are synchronised, invalid depth is rejected, and the input must be depth aligned to colour. Two visible connector classes are rejected as ambiguous. The marker should be small, flat and centred on the intended rigid-housing gripping spot; the approach TCP offset is configured separately.

Topic namespaces depend on the RealSense launch/version. Inspect and override them if needed:

```bash
source scripts/env.sh
ros2 topic list -t
ros2 param list /cable_pose_estimator
# Example custom namespace:
scripts/cablebot.sh depth \
  -p rgb_topic:=/camera/color/image_raw \
  -p depth_topic:=/camera/aligned_depth_to_color/image_raw \
  -p camera_info_topic:=/camera/color/camera_info
```

This baseline does **not** estimate connector mating axis/roll (`orientation_resolved=false`). Place the connector in a repeatable orientation and configure the pickup tool orientation. Replace `connector_detector.py` with learned/geometric detection later while retaining the output interface. Future port detection lives in `port_detector.py`; enabling it currently raises an explicit unimplemented error rather than producing guessed poses.

The mission needs calibrated TF from the D435 optical frame to `base_link` at the RGB timestamp. A wrist-mounted D435 needs tool-to-camera calibration and live robot TF; a fixed D435 needs measured base-to-camera calibration. D435 mounting is still undecided. Do not invent an identity transform to make the mission run. Without TF, the standalone CV test still works, while the mission's depth stage fails explicitly.

## 5. Gripper by itself

Mock terminal:

```bash
scripts/cablebot.sh gripper-mock
```

Commands in another terminal:

```bash
scripts/cablebot.sh grip 0.04 10.0  # open to 40 mm
scripts/cablebot.sh grip 0.00 10.0  # close: mock object contact at 15 mm
source scripts/env.sh
ros2 topic echo /gripper_state
```

Do not run this extra gripper server alongside the full mock launch, which already supplies one.

### Teensy 4.1 USB serial

The current reference hardware is Teensy 4.1, pin-6 SunFounder 20 kg servo, and an INA219 on pins 18/19 with 3.3 V logic and an external servo PSU. The [gripper bench guide](../firmware/teensy_gripper/README.md) documents wiring, firmware setup, high-level OPEN/CLOSE/HOME/STOP commands and continuous `/gripper/telemetry` readings. Your own Arduino code can implement the same JSON contract. The reference sketch defaults to actuation disabled until pulse positions, shunt scaling and electrical limits are verified.

The legacy MOVE protocol below still requires measured jaw position and grip evidence; this servo/INA219 reference explicitly refuses it. High-level commands do not satisfy the mission's grip contract. Physical operation and Teensy compilation remain unverified.

Protocol: newline-delimited JSON, USB Serial, default 115200 baud:

```json
{"cmd":"MOVE","id":1,"width":0.04,"effort":10.0}
{"id":1,"ok":true,"width":0.04,"object":false}
{"cmd":"MOVE","id":2,"width":0.0,"effort":10.0}
{"id":2,"ok":true,"width":0.015,"object":true}
{"cmd":"STOP","id":2}
```

`width` is measured jaw separation in metres. `effort` needs a defined/calibrated hardware interpretation. `object=true` must mean measured retained-object contact, not simply an acknowledgement or motor stall. Errors return `{"id":N,"ok":false,"error":"reason"}`. Include matching request IDs; the host ignores unrelated lines, enforces a timeout, and requests STOP on failure/cancellation. Firmware must enforce its own limits, stop handling and timeout.

After implementing and validating those details:

```bash
scripts/cablebot.sh gripper-serial \
  -p serial_device:=/dev/ttyACM0 -p baud_rate:=115200 -p max_width:=0.05
scripts/cablebot.sh grip 0.04 10.0
```

No serial port is opened in `disabled` or `mock` mode. The disabled mode is the node's default.

## 6. Path planning by itself

First bring up the UR driver and MoveIt using the course setup. For example, the supplied scripts are:

```bash
cd ~/4231SuppliedCode-main/4231_scripts
./setupFakeur5e.sh
# Real setup, after configuring the actual robot IP/calibration:
# ./setupRealur5e.sh
```

Those course scripts start their own GNOME terminals; inspect their IP, controller and calibration settings. They do not add Cablebot's gripper or fixture automatically.

Start the motion endpoint with the same **expanded** robot/SRDF models and kinematics YAML used by `move_group`:

```bash
scripts/cablebot.sh motion \
  urdf:=/absolute/path/to/expanded_robot.urdf \
  srdf:=/absolute/path/to/expanded_robot.srdf \
  kinematics:=/absolute/path/to/kinematics.yaml \
  tcp_link:=gripper_tcp
```

For an initial empty-arm planning test with the upstream UR model, use `tcp_link:=tool0`. Actual pickup needs the measured gripper/TCP model; `tool0` is not a substitute for that calibration. Expand Xacro using the same robot/calibration arguments as bringup, rather than editing generated XML by hand.

In another terminal:

```bash
scripts/cablebot.sh plan 0.40 0.10 0.35
```

This requests a pose plan and does not execute it. The command assumes `base_link` and keeps the gripper's current orientation (an all-zero quaternion in `/motion/move` means "keep orientation"); use `/motion/move` directly for other frames/orientations. The motion node rejects mismatched frames and invalid poses. The resulting trajectory is also available through normal MoveIt visualisation.

For execution, validate the planning scene against the real table/fixture/tool, and relaunch the motion endpoint with explicit execution flags:

```bash
scripts/cablebot.sh motion \
  urdf:=/absolute/path/to/expanded_robot.urdf \
  srdf:=/absolute/path/to/expanded_robot.srdf \
  kinematics:=/absolute/path/to/kinematics.yaml \
  execute:=true scene_ready:=true \
  config:="$PWD/config/local/pickup.yaml"

scripts/cablebot.sh move 0.40 0.10 0.35    # planned free-space motion
scripts/cablebot.sh linear 0.40 0.10 0.32  # full Cartesian path required
scripts/cablebot.sh motion-stop
# After confirming stationary state, clear the latched stop before a new debug move:
scripts/cablebot.sh motion-rearm
```

`scene_ready` is your explicit configuration assertion, not automatic scene validation. This code does not create measured table/fixture geometry. Add it to the running MoveIt scene and verify it in RViz first. Copy `src/cablebot_bringup/config/pickup.example.yaml` to `config/local/pickup.yaml`; measure the held housing's dimensions/offset and touch links, then set `payload_geometry_configured: true`. Attachment is required after confirmed grip before lift/transfer; unconfigured geometry causes the mission to fail.

Free-space motion uses MoveIt planning. Grasp descent/lift use collision-checked Cartesian paths, require a complete returned path, and are time-parameterised using configured velocity/acceleration scaling. Initial defaults are 0.05. No insertion/contact-compliance controller is included. Cable sag/tension is not represented by the rigid payload proxy; arrange sufficient slack and an unobstructed carry route.

## 7. Combine the real components step by step

Stop all mock nodes first; never run duplicate servers for the same motion or gripper endpoints. Start the independently tested webcam/workspace, RealSense/depth, gripper, UR/MoveIt and motion components from the sections above. Confirm the calibrated TF and planning scene, then start the mission only:

```bash
scripts/cablebot.sh mission \
  pickup_orientation_calibrated:=true tcp_z_offset:=0.0
```

`tcp_z_offset` is the measured **base Z** offset from the detected housing gripping point to the commanded TCP at grasp. The example zero is not a calibration. Staging, pregrasp and grasp all require a reachable fixed tool orientation. Additional mission parameters can be set by running the node directly:

```bash
source scripts/env.sh
ros2 run cablebot_mission mission_controller --ros-args \
  -p pickup_orientation_calibrated:=true \
  -p tcp_z_offset:=0.02 -p pregrasp_height:=0.06 \
  -p open_width:=0.032 -p closed_width:=0.0 \
  -p tool_quaternion:='[1.0, 0.0, 0.0, 0.0]'
```

Run `scripts/cablebot.sh next` once per stage. Inspect each pose and outcome. The close stage requires successful action completion with measured object contact (`stalled=true` under this project's protocol) and a successful collision-scene attachment. On any failure the mission requests stop and needs an explicit reset. Once the sequence is repeatable, use `scripts/cablebot.sh run` for the remaining stages.

That contact requirement applies to the default `gripper_interface: action`. The central `bringup.yaml` selects `gripper_interface: service`, because current firmware rejects width `MOVE` commands. In service mode the mission sends OPEN/CLOSE through `/gripper/control`, fails on a gripper fault or stale `/gripper/telemetry`, sends `/gripper/stop` on mission stop and `/gripper/rearm` on mission reset. Serial operation also needs `command_enabled: true` and configured firmware. Call `/mission/reset` once before the first stage to arm the firmware; with `HOME_ON_STARTUP=true` that first rearm moves the servo to 90 degrees.

**Service mode is open-loop.** Widths are hardcoded in `cablebot_gripper/gripper_geometry.py` (32 mm open = about 58.3 degrees, 0 mm closed = 150 degrees; 20 mm pitch diameter pinion, two racks). A successful CLOSE only means the command window finished: it does not confirm that a cable was gripped. The firmware also detaches servo PWM after each command window, so holding force during lift and transfer must be checked on the bench. The central YAML sets `use_ina219: false` because no INA219 is fitted, so there is no firmware current protection. `gripper-serial` does not load that YAML; pass `-p use_ina219:=false` when running it directly.

The mission freezes the accepted workspace target pair and grasp for the current trial. Keep the table, cable and fixture stationary between manually stepped stages; reset/re-observe if they move. Current transfer monitoring checks command results and initial grip evidence; continuous grip-loss/tension monitoring is a later addition.

## 8. Independent testing terminals

From the repository root, run these commands in separate terminals:

```bash
scripts/cablebot.sh mock    # terminal 1: synthetic backend and mission
scripts/cablebot.sh status  # terminal 2: observe mission state
scripts/cablebot.sh next    # terminal 3: manually request one stage
```

Repeat `next` only after inspecting each stage result. Use `stop` and `reset`
through the same CLI as described above.

To open independent real-camera tests:

```bash
gnome-terminal --working-directory="$PWD" --title='Webcam' -- \
  bash -c 'scripts/cablebot.sh webcam; exec bash'
gnome-terminal --working-directory="$PWD" --title='Workspace pixels' -- \
  bash -c 'scripts/cablebot.sh workspace; exec bash'
gnome-terminal --working-directory="$PWD" --title='D435' -- \
  bash -c 'scripts/cablebot.sh realsense; exec bash'
gnome-terminal --working-directory="$PWD" --title='Depth labels' -- \
  bash -c 'scripts/cablebot.sh depth; exec bash'
```

Replace the workspace command with its calibrated invocation when testing real waypoints. These camera commands do not automatically start robot motion or submit a mission goal.

## 9. Automated checks

```bash
source scripts/env.sh
/usr/bin/python3 tests/test_pickup_units.py
/usr/bin/python3 tests/test_cli_routing.py  # fake CLI routing; no hardware
/usr/bin/python3 tests/test_bringup_config.py  # Humble configuration only; no nodes
/usr/bin/python3 tests/test_simulation_scene.py # geometry/model construction, no nodes
# Run separately: fake-only headless MoveIt integration in DDS domain 97
/usr/bin/python3 tests/test_simulation_planning.py
# Optional uncalibrated tool variant: append --stub
/usr/bin/python3 tests/test_mock_mission.py
/usr/bin/python3 tests/test_gripper_serial.py
/usr/bin/python3 tests/test_gripper_transport.py
/usr/bin/python3 tests/test_gripper_firmware_policy.py  # native policy, not Teensy compilation
```

Unit tests cover stage progression, marker localisation, table projection, RGB-D classification/deprojection, invalid depth and ambiguity. The ROS integration test starts mock nodes only in ROS domain 87, checks all fourteen manual stages, a full action run, independent gripper control, injected motion failure, cancellation and missing observations. It shuts down its processes afterwards. The serial test uses a pseudo-terminal in ROS domain 88 to verify matching request IDs, open/close feedback and timeout/STOP behaviour without a Teensy. These tests do not validate physical calibration, actual MoveIt paths or Teensy firmware.

## Black cable / black fixture observation

For black objects on a light table, select `detection_mode: black` in the
`port_locator` and `cable_pose_estimator` node sections of your local bringup YAML.
This is dark foreground segmentation, not learned connector/port recognition.
Both cameras search the entire image: cables may be anywhere. The webcam
classifies elongated dark components as cable candidates and compact filled
rectangles as fixture candidates, using rotated bounding rectangles. There are
no separate cable/fixture regions. Example local settings:

```yaml
port_locator:
  ros__parameters:
    detection_mode: black
    black_max_value: 65
    min_area: 100.0
    cable_min_aspect: 4.0
    fixture_max_aspect: 2.0
    fixture_min_fill: 0.7
cable_pose_estimator:
  ros__parameters:
    detection_mode: black
    black_max_value: 65
    min_area: 100.0
```

Merge into existing node sections and remove old `cable_roi` / `fixture_roi`
settings. Restart bringup. View `/webcam/debug_image` for labelled candidate
contours and `/depth/debug_image` for depth observations. Increase
`black_max_value` (0–255) for grey-looking black surfaces; decrease it to exclude
shadows. Webcam shape thresholds control long/short side ratio and fixture
contour area divided by rotated rectangle area. D435 uses ratios 4.0/2.0 and
fixture fill 0.7. Exactly one cable and one fixture, with no unknown components,
are required for webcam waypoints; D435 requires exactly one cable and no unknown
components. Multiple cables are deliberately ambiguous. Clipped objects are
excluded. Touching cable/box components, curled cables, shadows and other dark
objects can defeat shape classification; this heuristic does not reliably
separate touching objects. Webcam projection still needs measured table
calibration; a box top above the table introduces parallax.

D435 black mode publishes `connector_type: unknown`, with unresolved orientation
and a heuristic confidence of 0.5, only when a single cable-shaped component has valid depth at
its centroid. The point is an observed dark-component centre, not a validated
connector grasp pose. The mission rejects unknown connector types; do not use
these observations for autonomous pickup. Actual USB-A/RJ45 identification and
safe connector grasp selection require further perception work. Set
`detection_mode: markers` to retain the existing coloured-label baseline.

## 10. Camera/perception data collection with rosbag

Today's capture target is both real camera feeds, aligned depth and intrinsics,
webcam marker pixels/debug images, connector XYZ/classification, workspace
waypoints (when calibrated), mission status and TF. No full pickup is required.
Build first after adding the capture launch file. Connect the webcam and D435;
stop other camera acquisition processes. In the last hardware check only the
built-in webcam was detected; the D435 still needs to be connected and tested.

Terminal 1 (repository root):

```bash
source scripts/env.sh
scripts/cablebot.sh capture
# Optional local central configuration:
# scripts/cablebot.sh capture bringup_config:="$PWD/config/local/bringup.yaml"
```

This uses the existing camera/perception/mission stack and configured UR5e/RViz.
The capture entrypoint forces execution and scene readiness false and disables
the gripper node, even if the central YAML enables them. It submits no mission goal.
Fake mode remains the default. For physical robot state, use the local config
with `robot_mode: real`, `robot_ip` and an extracted `robot_calibration` file as
shown above. Real capture leaves the trajectory controller inactive and disables
MoveIt execution, including RViz execution. Stop duplicate robot/motion servers
in this DDS domain. Robot TF is synthetic in fake mode and comes from the UR
driver's joint states in real mode; verify state reception before recording.
D435 internal TF and image/depth measurements come from the physical camera.

Terminal 2: confirm actual data before collecting a longer run:

```bash
source scripts/env.sh
ros2 topic hz /webcam/image_raw
# Ctrl-C, then:
ros2 topic hz /camera/camera/color/image_raw
# Ctrl-C, then:
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
# Ctrl-C, then:
ros2 topic echo /cable_pose --once
```

Use a blue/yellow label on the connector and a red fixture marker as described
above. `/webcam/detections` contains image pixel coordinates. `/cable_pose`
contains marker XYZ in the D435 colour optical frame (metres), classification and
`orientation_resolved=false`; it is not a calibrated base-frame grasp pose.
No marker/valid depth means no detection message. `/workspace_waypoints` is absent
without table calibration. You can still record all raw camera data and pixels.
RViz's two Image displays show the camera feeds; for annotated outputs change an
Image display to `/webcam/debug_image` or `/depth/debug_image`.

Terminal 3 (or reuse terminal 2):

```bash
scripts/cablebot.sh record
# Or choose a new output directory (must not already exist):
# scripts/cablebot.sh record "$PWD/recordings/labelled_connector_trial_01"
```

Before creating a bag, the recorder waits up to 15 seconds for nonempty images
on `/webcam/image_raw`, `/camera/camera/color/image_raw` and
`/camera/camera/aligned_depth_to_color/image_raw`. It cancels if any stream is
missing; keep camera bringup running in a separate terminal with the same
`ROS_DOMAIN_ID`. Recording does not start acquisition. Camera subscriptions use
best-effort, volatile QoS to accept sensor-data publishers.

The recorder selects camera RGB/depth/camera-info, both debug images, webcam
pixels, workspace waypoints, cable pose, mission status, gripper state/electrical telemetry (if a gripper is running), TF and ROS logs. Missing
topics remain missing: recorder startup alone is not confirmation of camera
capture. It discovers publishers appearing later and requests transient-local
`/tf_static` history. Keep the recording short initially (10–20 seconds), then
press **Ctrl-C in the recorder terminal first** and leave the camera launch
running until the bag is finalised. Raw image streams can consume substantial
disk space; inspect `df -h .` and the bag size before long trials. Output goes to
ignored `recordings/session_TIMESTAMP/` as SQLite `.db3` plus `metadata.yaml`.

```bash
ros2 bag info recordings/session_TIMESTAMP
```

Check nonzero message counts for the webcam, D435 colour, aligned depth, colour
camera info and task status. Check `/cable_pose` when a valid labelled connector
was present. An absent calibration-dependent topic is expected until calibrated.
Record trial notes separately: marker colour/type, known ruler distance, camera
placement, lighting and calibration filenames. Rosbag stores ROS topic messages,
not RViz screenshots, parameter files or `/mission/next` service request/results.
`/task_status` stores the current stage/failure flags, not numeric move targets.
Copy the central YAML/calibration files alongside the bag for reproducibility.

The mission stays at `observe_workspace` until stepped. With measured table
calibration, `scripts/cablebot.sh next` can accept the workspace observation;
the next stage requests motion and is rejected in capture mode. Do not run the
full mission to collect stationary perception data. Depth perception publishes
independently of mission progression and does not require camera-to-base TF.

For playback, first stop live camera/mission bringup to avoid duplicate publishers:

```bash
source scripts/env.sh
ros2 bag play recordings/session_TIMESTAMP
# In another sourced terminal:
# ros2 run rviz2 rviz2 -d src/cablebot_bringup/config/cablebot_sim.rviz
```

Camera Image displays can be used during playback; a standalone RViz session may
show MoveIt panel errors because no live planning server is running. Recorded
mission status is playback data, not a newly executing mission. This workflow
records observations, not physical pickup validation.

### Open-loop servo bench option

The [Teensy configuration guide](../firmware/teensy_gripper/README.md) documents
`use_ina219:=false` on the ROS gripper node for timed OPEN/CLOSE/HOME without a
sensor. It selects the mode over serial; the INA219 may be present or absent.
Flash the updated protocol once; subsequent mode changes require a node restart.
The default `use_ina219:=true` requires a functioning sensor for motion. Configure calibrated servo pulse and
angle endpoints, safe `MIN_GRIPPER_ANGLE_DEG` / `MAX_GRIPPER_ANGLE_DEG`, and
`HOME_ANGLE_DEG=90` (assumed half-open) before enabling actuation.
With firmware `HOME_ON_STARTUP=true`, the gripper commands 90° once after USB mode selection, explicit REARM and
configuration/sensor checks pass. Firmware actuation enable controls
this startup motion independently of ROS's service gate. Set it false for explicit
HOME only. Wait for the startup command window before issuing service commands.
OPEN/CLOSE targets are ROS `open_angle_deg` / `close_angle_deg` parameters, sent
as `angle_deg` with each serial request; the firmware enforces its own travel
bounds. Set these under `gripper_controller.ros__parameters` in central YAML, or
pass `-p open_angle_deg:=145.0 -p close_angle_deg:=35.0` to `gripper-serial`
(example angles only). Firmware and ROS host must both be updated because old
angle-free OPEN/CLOSE requests are rejected. Existing `gripper-serial` and
`gripper-open` / `gripper-close` / `gripper-home` commands remain the same.
Electrical telemetry remains invalid with an OPEN LOOP detail, and no electrical
limits or object-contact evidence are available in this mode. The mission still
requires measured grip feedback and cannot use this firmware for real pickup.

### Measuring gripper current before selecting limits

Use the [firmware current calibration guide](../firmware/CURRENT_CALIBRATION.md)
and `/usr/bin/python3 firmware/calibrate_gripper.py --help`. The tool owns the
USB serial port directly; stop ROS/serial-monitor owners first. Disable firmware
startup homing for calibration and verify INA219 scaling. It records labelled
trials as CSV/JSON, rejects invalid/stale telemetry and sends STOP after explicit
motion trials. It never clears faults automatically or weakens firmware limits.
Idle recording needs no actuation; motion needs existing calibrated pulses and
provisional component-based electrical limits. Repeated trials plus explicit
margin/ceiling can produce an overcurrent candidate for review, not proof of grip.

### Current-based CLOSE contact observation

The [Teensy guide](../firmware/teensy_gripper/README.md#current-based-contact-detection-for-close)
describes optional `CURRENT_CONTACT_ENABLED` detection, its calibrated
`CONTACT_CURRENT_A` threshold, startup-ignore window and sustained-current dwell.
It is disabled by default. Collect calibration baselines with it disabled first;
then configure, compile and upload only after choosing a threshold from measured
empty-close versus cable-contact traces. Electrical faults retain priority.

ROS `require_current_contact:=true` makes the bench CLOSE service require the
MCU's structured current-contact result instead of accepting timed completion.
`GripperControl` responses and `GripperTelemetry` expose separate
`contact_checked` / `current_contact_detected` flags; telemetry also identifies
the observed CLOSE with `contact_command_id`. Rebuild the workspace and restart
consumers for these interface additions. A detected contact ends the bounded
command and detaches PWM, so the observation is historical, not live retention.
No-contact timeout fails; new motion/STOP/REARM/fault clears the observation.
The mission's measured-width/verified-grip action remains separate: current alone
can also indicate jams/end stops and does not establish a safe lift or carry.

### ROS selection of INA219 versus open-loop mode

Set `gripper_controller.ros__parameters.use_ina219` in central YAML, or launch:

```bash
scripts/cablebot.sh gripper-serial -p use_ina219:=true -p command_enabled:=true
# Or, with INA219 optionally unplugged:
scripts/cablebot.sh gripper-serial -p use_ina219:=false \
  -p require_current_contact:=false -p command_enabled:=true
```

Stop the previous serial owner first. The host negotiates `SET_SENSOR_MODE` and
requires matching acknowledgement. Selection leaves the servo disarmed; inspect
telemetry and explicitly REARM before movement. Startup HOME, if configured,
waits for that rearm. Changing this read-only parameter requires restarting the
node; it does not require reflashing after the updated sketch is installed.
No sensor reads occur before selection or in open-loop mode. Sensor failures in
INA219 mode fault instead of falling back. Mode changes do not clear faults, and
active commands reject them. The calibration tool always selects INA219 mode.
