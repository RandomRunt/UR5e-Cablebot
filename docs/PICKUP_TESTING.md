# Pickup and transfer: incremental testing

This implementation stops with the cable **held at the fixture staging waypoint**. It does not insert, release, return home, or loop over multiple cables. Test one labelled cable on a stationary table at a time.

There are three independent boundaries:

```text
webcam -> port_perception_pkg -> /workspace_waypoints ---+
D435   -> cable_perception_pkg -> /cable_pose -----------+-> mission_pkg
                                                          | /motion/move
                                                          v
                                                    manipulation_pkg -> MoveIt -> UR
                                                          | /gripper_command
                                                    gripper_control_pkg -> Teensy
```

`mission_pkg` sequences the experiment. `manipulation_pkg/motion_controller` owns planning/execution and the held-connector collision proxy. This prototype uses direct motion/gripper endpoints to keep each test decoupled; `/manipulate_cable` remains a future complete-operation interface, and its old stub is not used here. `verification_pkg` is not involved because this experiment does not insert anything.

## 1. Build and environment

From the repository root:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh
```

The scripts source Humble and this workspace automatically. `PYTHONNOUSERSITE=1` avoids the local NumPy/setuptools conflicts found on the development machine. Required ROS dependencies are declared in package manifests; use the team's normal dependency installation workflow, for example:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Camera tests use `cv_bridge`, OpenCV and `message_filters`. The D435 hardware additionally needs the upstream `realsense2_camera` package. Firmware uses ArduinoJson 7. No model weights are needed for the marker baseline.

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

The board is known, but motor driver, pins and sensors are not. The host interface is implemented; `firmware/teensy_gripper/teensy_gripper.ino` is a reference protocol skeleton that refuses MOVE until the motor/sensor implementation is supplied. There is no claim that it can drive the current hardware as supplied.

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

This requests a pose plan and does not execute it. The command assumes `base_link` and downward tool orientation; use `/motion/move` directly for other frames/orientations. The motion node rejects mismatched frames and invalid poses. The resulting trajectory is also available through normal MoveIt visualisation.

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
ros2 run mission_pkg mission_controller --ros-args \
  -p pickup_orientation_calibrated:=true \
  -p tcp_z_offset:=0.02 -p pregrasp_height:=0.06 \
  -p open_width:=0.04 -p closed_width:=0.0 \
  -p tool_quaternion:='[1.0, 0.0, 0.0, 0.0]'
```

Run `scripts/cablebot.sh next` once per stage. Inspect each pose and outcome. The close stage requires successful action completion with measured object contact (`stalled=true` under this project's protocol) and a successful collision-scene attachment. On any failure the mission requests stop and needs an explicit reset. Once the sequence is repeatable, use `scripts/cablebot.sh run` for the remaining stages.

The mission freezes the accepted workspace target pair and grasp for the current trial. Keep the table, cable and fixture stationary between manually stepped stages; reset/re-observe if they move. Current transfer monitoring checks command results and initial grip evidence; continuous grip-loss/tension monitoring is a later addition.

## 8. GNOME terminal shortcuts

From the repository root, open the three mock testing terminals:

```bash
scripts/open_debug_terminals.sh
```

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

Replace the workspace command with its calibrated invocation when testing real waypoints. These scripts do not automatically start robot motion or submit a mission goal.

## 9. Automated checks

```bash
source scripts/env.sh
/usr/bin/python3 tests/test_pickup_units.py
/usr/bin/python3 tests/test_mock_mission.py
/usr/bin/python3 tests/test_gripper_serial.py
```

Unit tests cover stage progression, marker localisation, table projection, RGB-D classification/deprojection, invalid depth and ambiguity. The ROS integration test starts mock nodes only in ROS domain 87, checks all eight manual stages, a full action run, independent gripper control, injected motion failure, cancellation and missing observations. It shuts down its processes afterwards. The serial test uses a pseudo-terminal in ROS domain 88 to verify matching request IDs, open/close feedback and timeout/STOP behaviour without a Teensy. These tests do not validate physical calibration, actual MoveIt paths or Teensy firmware.
