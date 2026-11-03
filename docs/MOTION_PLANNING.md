# 3.1.3 System Visualisation + Gateway 2 Motion Planning

Owner: Ashwin (MoveIt 2, TF and visualisation).
Target: Ubuntu 22.04, ROS 2 Humble, UR5e.

**Gateway 2 success criterion:** RViz accurately shows the live robot state, and at
least one representative MoveIt path is executed successfully on the real UR5e.

## Checklist status

| Checklist item | Where | State |
| --- | --- | --- |
| UR5e + custom gripper URDF/Xacro | `cablebot_description/urdf/cablebot.urdf.xacro`, `cablebot_gripper.xacro`, `config/gripper.yaml`, `meshes/gripper/end_effector_housing.stl` | Done. Housing mesh and mounting come from `gripper/CAD/CustomEndEffectorHousing.step`. Jaw envelope and TCP are **placeholders: measure them**. |
| Gripper collision geometry | `gripper_base_link` (housing box) and `gripper_jaws_link` (jaw envelope) | Done. Only the touching pairs are excluded in the SRDF. |
| `robot_state_publisher` + TF frames | UR driver RSP receives the same generated Cablebot model as MoveIt and RViz | Done: `tool0 → gripper_base_link → gripper_tcp`, `world → pc_backplate → port_usb_a/port_rj45`, `world → cable_pick`. `camera_link` is published only after calibration. |
| PC/backplate collision geometry | `config/workcell.yaml` → `pc_case` and `backplate` MoveIt world objects (fake **and** real mode) | Done. Positions are **placeholders: measure them**. |
| Free-space moves (UR `movej`-like) | `motion_controller`: nearest collision-free IK goal, then Pilz `PTP` (`ptp_pipeline`); OMPL `RRTConnectkConfigDefault` fallback (also the RViz panel default) | Done. Section 1a. |
| Cartesian paths for alignment/insertion | `/motion/move` with `cartesian: true` (2 mm steps, ≥ 99.9 % required, slower 3 % speed, joint jump > 0.3 rad per step rejected) | Done. Used for pick, lift, align and retreat. |
| Representative path Home → Approach → Pick → Move-to-PC → Align | `ros2 run cablebot_mission representative_path` (`scripts/cablebot.sh demo`) | Done. Fake execution passes end to end, twice in a row. |
| RViz: robot, end-effector, cable/port poses, planned trajectory | `cablebot_bringup/config/cablebot_sim.rviz` plus the `pose_markers` node | Done. Shows the live robot, gripper, TCP/port/cable frames, detections, path targets, current target and planned path. |
| Full mission cycle (pick → rotate → insert 10 mm → release → retreat → home → repeat) | `cablebot_mission` stages, `/motion/insertion_contact`, `MoveToPose.follow_up` / `velocity_scale` | Done in simulation on the real MoveIt endpoint. Section 1b. |
| Test execution on real UR5e | Procedure below | **You must run it** in the lab. |

**Rebuilt gripper (2026-11-03).** TCP z is now 0.113 m and the finger tips are at 0.115 m, assuming the flange interface adds no height above the model. Real runs recorded before this date do not validate this model. Measure flange to finger tips, the TCP y offset and the camera frame before real motion. For small corrections, edit `tcp_adjust_mm` in `gripper.yaml` and relaunch (rebuild `cablebot_description` if you did not use `--symlink-install`). The RViz housing mesh is still the old part.

## 1. Simulation (home, no hardware)

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source scripts/env.sh

# Terminal 1: fake UR5e + gripper + table/walls + PC/backplate + RViz, FAKE execution on
scripts/cablebot.sh sim execute:=true scene_ready:=true velocity_scale:=0.5

# Terminal 2
scripts/cablebot.sh home              # plan to home (plan-only)
scripts/cablebot.sh demo -p execute:=true
```

Expected summary (times vary):

```
home        OK  Executed
approach    OK  Executed  (Pilz PTP)
pick        OK  Executed  fraction=1.000   (Cartesian)
grasp       OK  held connector: Held connector attached
lift        OK  Executed  fraction=1.000
move_to_pc  OK  Executed  (Pilz PTP)
align       OK  Executed  fraction=1.000
retreat     OK  Executed  fraction=1.000
return_home OK  Executed
```

Useful options for the demo (`-p name:=value`):

| Parameter | Default | Meaning |
| --- | --- | --- |
| `execute` | `false` | Plan-only unless true. The motion endpoint must also be launched with `execute:=true scene_ready:=true`. |
| `confirm` | `false` | Waits for Enter before each stage. **Use this on the real robot.** |
| `stages` | all | For example `"[home, approach, pick]"`. |
| `port_frame` | `port_usb_a` | Or `port_rj45`. |
| `use_detection` | `false` | Takes the grasp position from the live `/cable_pose`. |
| `use_gripper` | `false` | Sends Teensy OPEN before the approach and CLOSE at the grasp. |
| `approach_height`, `pre_align_distance`, `align_distance`, `plug_tip_offset` | 0.10, 0.10, 0.04, 0.028 m | Path geometry. |

## 1a. How free-space moves are planned

Each free-space `/motion/move` and `/motion/named` request is planned like a UR `movej`:

1. **Goal joints.** Collision-free IK (`/compute_ik`) is solved from several seeds:
   the current joints, the current joints with the base turned toward the target,
   and home. Each joint is shifted by ±2π to the angle nearest the current one
   where limits allow. The solution closest to the current joints is used. With
   `follow_up` (a later straight line), the end of the line is solved first and the
   target is chosen nearest to it, so the line stays on one arm branch.
2. **Straight joint-space motion.** Pilz `PTP` moves all joints together in a
   straight joint-space line: the shortest joint path, and the same path every run.

   IK goals are chosen deterministically: each starting guess is solved without
   collision checking and then checked against the planning scene. They also stay in
   one **arm configuration**. Gripper pointing down: the home configuration (elbow up,
   wrist down). Gripper horizontal (`horizontal_tool_wrist_sign: 1`): wrist **up**,
   because with the wrist down a horizontal gripper just above the box hangs wrist 1
   into the table. The wrist changes over in `move_fixture` (high, ending straight above
   the port) and back in `return_home`. A wrist-up home (same gripper pose) avoids the
   change in simulation, but moving to it on the pendant caused a protective stop, so
   the pendant home is kept. If the nearest goal is blocked for a straight
   motion, up to 4 alternatives in the **same** configuration are tried before OMPL
   plans around the obstacle.
   move_group re-checks every sampled state against the planning scene and rejects
   the plan if any collides.
3. **Two straight segments.** If the direct line is blocked, PTP tries "turn the base
   first, then reach" and "reach first, then turn the base". Both segments are
   planned and checked before anything moves, and run as one trajectory.
4. **OMPL RRTConnect** is the last resort, and the motion endpoint logs a warning when
   it is used. Its paths are random and longer.

Home (`named_targets.home`, the lab pendant home `[90.63, -93.11, 105.63, -102.56, -90.30, 90.63]°`) is on the same
elbow/wrist branch as the pick and insert poses. A home on the other branch
forces an elbow swing and a wrist flip on every home ↔ work move, however good the planner.

Measured on the fake UR5e (demo, `velocity_scale:=0.5`): joint travel per cycle fell
from about 50 rad, with RRT detours and occasional failures, to 20 rad. Total motion
time fell from about 40 s to 25 s, and repeated runs gave identical paths. Most of
the remaining time is the 3 % Cartesian descent and lift (`cartesian_velocity_scale`).

Settings in `bringup.yaml → motion_controller`: `ptp_pipeline` (`''` = OMPL only),
`ptp_planner_id`, `ompl_pipeline`, `planner_id`, `cartesian_max_joint_step`,
`named_targets.home`. Without the `pilz_industrial_motion_planner` package, moves use
OMPL only.

Plan-only runs plan each stage from the **current** state. Later stages are therefore
only meaningful after execution (fake or real).

Automated checks:

```bash
python3 tests/test_motion_description.py          # model/scene/launch/geometry, offline
python3 tests/test_representative_path_sim.py     # full fake run x2, DDS domain 98
python3 tests/test_simulation_planning.py         # scene + execution gates
```

## 1b. Mission cycle (expected robot behaviour)

The mission (`scripts/cablebot.sh next` / `run`) implements the full cycle. The
cable lies **flat** on the table; the port box (200 × 80 × 80 mm, long side facing
the robot) has its ports **on the top face**, and insertion is straight down.

| # | Stage | Motion | Behaviour step |
| --- | --- | --- | --- |
| 1 | `home` | `/motion/named home` | 1. Start at home |
| 2 | `move_cable` | free-space (Pilz PTP; RRTConnect fallback); gripper keeps its orientation, turning only with the base | 3. Travel to waypoint 1 |
| 3 | `observe_depth` | D435 → `/cable_pose` | 3a–b. Cable type (USB-A / RJ45) and grip spot |
| 4 | `open_gripper` | gripper | |
| 5 | `approach` | free-space above the grip spot, then Cartesian down | 3c–d. Plan and move to the grip spot |
| 6 | `close_gripper` | gripper; held-plug box attached | 3e. Grip |
| 7 | `lift` | Cartesian up, then free-space to waypoint 1 (orientation kept) | 3f. Back to waypoint 1 |
| 8 | `move_fixture` | free-space, **turning the gripper horizontal** (insertion orientation) high in the air | 4. Travel to waypoint 2 |
| 9 | `pre_insert` | short free-space move to above the URDF port for the detected type (plug already pointing down, tip 30 mm above); then Cartesian to 5 mm above | 4a–b. URDF port location, path plan |
| 10 | `insert` | only plug ↔ backplate/PC contact allowed; slow Cartesian (1 % speed) to 10 mm deep | 4c. Move into the port |
| 11 | `release` | gripper open; held box removed; contact permission revoked | 4d. Release |
| 12 | `retreat` | Cartesian 30 mm straight up, then free-space to waypoint 2, gripper still horizontal | 4e. Up, then back to waypoint 2 |
| 13 | `return_home` | `/motion/named home` | 5. Home |
| — | `repeat:=true` | restarts at `move_cable`; ends when no cable is seen | 6. Repeat |

**Orientation and approach (2026-11-02, after the first real run).** The gripper keeps
its home orientation from home until the cable is picked (the cable is laid with its plug
tip pointing away from the robot, matching it; `use_detected_yaw: true` turns the grasp to
a detected plug direction instead). After the pick it turns once, in `move_fixture`, to a
staging pose 10 cm above the port, and inserts **from the far side of the box**: the
gripper reaches over the box with its body pointing back toward the robot (port frames
yaw π in `workcell.yaml`). That pose fits the home arm posture (elbow up, wrist down), so
the wrist never flips; from the robot side only wrist-up or elbow-down postures fit, and
the real robot started a wrist flip there. Simulation: about 20 rad per cycle, no wrist
over 2 rad in any stage, no RRT.

**Flat plug → vertical insertion.** At pickup the gripper points straight down and
grips the flat plug across its width, with the plug tip along −tool x. At the port the
mission applies `port_grasp_rpy` = [0, 90°, 0] in the port frame: the gripper turns
horizontal, its body pointing back toward the robot, and the plug tip points straight
down into the port. The plug's pose relative to the TCP is the same for every cable,
so the insertion pose is too.

**Cable direction.** When the D435 detection sets `orientation_resolved: true`, the
grasp turns to the plug's direction on the table. Interface for perception:
`ConnectorDetection.grasp_pose` orientation **+x = direction the plug tip points**,
along the table; z up. Without it, the fixed `tool_quaternion` is used (cable along
base x, tip toward the robot).

**Grasp height.** The finger tips reach 2 mm below the TCP. The grasp TCP is never
lower than `grasp_min_tcp_height` (0.005 m), so the fingers stay 3 mm off the table and the 9 mm held-plug box clears it even
if the detection reports the top of a flat plug.

To change how the connector is turned:
* **Plug tip points along +tool x at pickup:** set `port_grasp_rpy: [0, -1.5708, 0]`.
* **Connector upside down (USB-A) or clip on the wrong side (RJ45):** rotate the port
  frame about its insertion axis with `ports[*].rpy[2]` in `workcell.yaml` (π flips it).

The planner computes the rotating free-space move so the arm configuration also
allows the straight descent that follows (the `follow_up` field of `MoveToPose`).
Without it, the wrist may meet the table.

Mission parameters (`bringup.yaml → mission_controller`):

| Parameter | Value | Note |
| --- | --- | --- |
| `insertion_depth` | 0.010 m | |
| `pre_insert_height` | 0.03 m | |
| `align_height` | 0.005 m | |
| `retreat_height` | 0.03 m | |
| `insertion_velocity_scale` | 0.01 | |
| `plug_tip_offset` | 0.028 m | **measure** |
| `port_frame_usb_a` / `port_frame_rj45` | `port_usb_a` / `port_rj45` | |
| `start_home`, `repeat` | | |

Insertion is **position-only**: there is no force or torque sensing. If the port
position is off by more than about 1 mm, the plug jams instead of seating. Measure the
port frames carefully, and keep the pendant speed low during the first insertions.

Test the full cycle in simulation without cameras. Synthetic observations come from
`mock_backend -p serve_motion:=false`, and real MoveIt does the planning (see
`tests/test_representative_path_sim.py`). For a flat cable at an angle:

```bash
scripts/cablebot.sh sim execute:=true scene_ready:=true velocity_scale:=0.3        # 1
# each of the next terminals: cd ~/cablebot_ws && source scripts/env.sh
ros2 run cablebot_bringup mock_backend --ros-args -p serve_motion:=false \
  -p waypoint_1:=[0.25,0.25,0.25] -p waypoint_2:=[0.33,0.30,0.30] \
  -p grasp:=[0.25,0.25,0.015] -p connector_type:=usb_a \
  -p orientation_resolved:=true -p cable_yaw:=0.6                                   # 2
ros2 run cablebot_gripper gripper_controller --ros-args -p mode:=mock               # 3
ros2 run cablebot_mission mission_controller --ros-args -p pickup_orientation_calibrated:=true  # 4
scripts/cablebot.sh next                                                            # 5, once per stage
```
`cable_yaw` is the plug-tip direction in radians, and `connector_type` is `usb_a` or
`rj45`. RViz shows the detected plug (marker), the held plug box after the grip, and the
plug entering the port. The grey cable model drawn at `cable_pick` doesn't move; it
belongs to the demo path.

**No webcam (2026-11-03).** `move_cable` goes to `observation_position` (default TCP [0.177, 0.25, 0.195]), which centres the D435 about 0.23 m above the demo cable at [0.25, 0.25]. `close_gripper` uses a per-connector width: USB 14.5 mm (about 108.5 degrees), RJ45 10 mm (about 121.4 degrees). `/cable_pose` detection is not finished, so `bringup.yaml` sets `connector_source: demo`: `observe_depth` uses the fixed `demo_connector_position` and `demo_connector_type` without observing anything. Place the connector there. Set `connector_source: detection` once detection is ready.

## 2. What RViz shows

* **MotionPlanning → Scene Robot.** The live robot from `/joint_states`, including the
  CAD gripper housing (grey) and the jaw envelope (translucent orange).
* **Scene Geometry.** MoveIt collision objects: table, four safety boxes, PC case,
  backplate, and the held connector once it is attached.
* **Planned Path.** Every `/motion/move` and `/motion/named` plan, Cartesian moves
  included, is published on `/display_planned_path`.
* **Cablebot frames (TF).** `tool0`, `gripper_tcp`, `cable_pick`, `pc_backplate`,
  `port_usb_a`, `port_rj45` and the camera frames.
* **Cable/port detections.** Live `/cable_pose`, `/port_pose` and `/workspace_waypoints`
  as markers: connector box, grasp arrow, labels.
* **Representative path targets.** Axes for the approach, pick, move_to_pc and align targets.
* **Motion target.** The most recent requested TCP pose.

To regenerate the RViz file after changing displays, run
`python3 scripts/make_sim_rviz.py --update`.

## 3. Measuring the real geometry (before real execution)

All values are in metres and radians. Edit the files under
`src/cablebot_description/config/`, then rebuild or relaunch.

1. **Gripper (`gripper.yaml`).**
   * `mount.yaw`: the clocking of the housing on the flange (0, ±π/2, π). Compare the
     RViz housing with the real tool after launching.
   * `jaws_collision`: a box that contains the jaws fully open. Measure from the flange
     face (tool0 z = 0).
   * `tcp.xyz`: the centre between the finger pads when closed on a plug. Then set
     `measured: true`.
2. **PC and ports (`workcell.yaml`).** The default is a 15 × 16 × 10 cm fixture with
   its backplate facing up and the ports 25 mm from the edge nearest the robot. Use
   the robot as the measuring tool. With the
   driver running, put the arm in freedrive and touch the port centre with the gripper
   TCP, then read the pose:
   ```bash
   ros2 run tf2_ros tf2_echo base_link gripper_tcp
   ```
   Set `backplate.xyz` to the plate's top face centre, and `ports[*].xyz` relative to
   the backplate frame (+z down into the port; +x horizontal, the direction the
   gripper faces). Set `pc_case` to the box
   that encloses the whole PC.
3. **Table and walls.** The reference boxes in `simulation_scene.yaml` model the
   MTRN4231 bench. Check them against the real bench, then add `simulation_scene:=true`
   in real mode, so the table is in the collision scene.
4. **D435 on the gripper (`workcell.yaml → cameras`).** The D435 is mounted on the
   gripper, so `camera_link` hangs off `tool0` and moves with the arm. The team measured
   camera → grip point = (0, +105, −75) mm, which gives tool0 → camera_link
   `[0, 0.105, 0.078]` with the camera looking down the tool axis. The mission converts
   every D435 detection using the arm pose at the moment the image was taken.
   Verify it once on the robot:
   * **Side.** In RViz (TF display), the `camera_link` axes must sit on the same side
     of the gripper as the real camera. If they sit on the opposite side, set
     `xyz: [0.0, -0.105, 0.078]`.
   * **Rotation and accuracy.** Put the cable directly under the gripper (jog the TCP
     just above it), move up about 30 cm, and run the D435 detection
     (`scripts/cablebot.sh depth`). The `/cable_pose` marker in RViz must appear under
     the gripper, within about 5 mm of where the TCP was. If it's mirrored or rotated
     around the camera, change the camera roll `rpy[0]` to `1.5708`, `-1.5708` or `3.1416`.
   * Keep the camera at least about 0.3 m above the cable when observing: that's the
     D435's minimum depth range. The webcam waypoint height (`waypoint_z` 0.35 m TCP)
     puts the camera about 0.43 m up.
5. **Held connector (`bringup.yaml → motion_controller`).** Set `payload_dimensions`
   and `payload_offset` to the measured plug, then `payload_geometry_configured: true`.
6. **UR payload on the teach pendant.** Set the gripper mass and centre of gravity
   (≈0.15 kg, ≈30 mm along tool z until it is weighed). MoveIt does not set this.

## 4. Real UR5e test procedure (Gateway 2)

Preconditions: the External Control URCap program is installed; the robot IP is
192.168.0.100 (course setup); you have an extracted calibration, or the course
nominal file in `config/local/ur5e_calibration.yaml`. One person holds the
**emergency stop** and the area is clear.

**Step 0: network and calibration (once per machine).**
* The robot and the PC must be on the same subnet (for example PC 192.168.0.77/24).
  The UR driver needs the robot to connect *back* to the PC (ports 50001–50004). A
  Parallels/VirtualBox VM on NAT cannot accept that connection. Switch the VM network
  to **Bridged** on the Ethernet adapter that goes to the robot, or use a lab Ubuntu PC.
  Check with `ping 192.168.0.100`.
* On the pendant, External Control URCap → *Host IP* = the PC's 192.168.0.x address.
* Extract the factory calibration:
  ```bash
  mkdir -p config/local
  ros2 launch ur_calibration calibration_correction.launch.py \
    robot_ip:=192.168.0.100 target_filename:="$PWD/config/local/ur5e_calibration.yaml"
  ```
  If that fails, copy the nominal file for a plan-only first look
  (`cp /opt/ros/humble/share/ur_description/config/ur5e/default_kinematics.yaml config/local/ur5e_calibration.yaml`).
  Nominal kinematics are a few millimetres off the real arm.

**Terminal-only operation (headless).** With `headless_mode: true` (local config, or
`headless_mode:=true`), the pendant stays in **Remote Control** and the driver sends its own
program: no External Control program is loaded or played. Use `scripts/cablebot.sh robot-status`,
`robot-on` (power + brakes), `robot-program` (resend the program after a stop) and
`robot-unlock` (clear a protective stop and resend). Without headless mode, play the External
Control program on the pendant (Local mode).

**Step 1: live state, plan-only.**
```bash
scripts/cablebot.sh pickup robot_mode:=real robot_ip:=192.168.0.100 \
  robot_calibration:="$PWD/config/local/ur5e_calibration.yaml" simulation_scene:=true \
  launch_webcam:=false launch_d435:=false launch_perception:=false \
  launch_gripper:=false launch_mission:=false
```
Press play on the External Control program on the pendant. Move the arm in freedrive
and confirm that RViz follows it 1:1, and that the gripper housing orientation matches
the real tool. Take a screenshot side by side with the real robot: this is the
"live robot state" evidence.

**Step 2: inspect plans without moving.**
```bash
scripts/cablebot.sh home      # plan only
scripts/cablebot.sh demo      # every stage planned from the current state
```
Check the purple planned path in RViz. Nothing moves, because the controller is
inactive and execution is disabled.

Before the first execution, check the **home pose** (`named_targets.home`, the lab
pendant home `[90.63, -93.11, 105.63, -102.56, -90.30, 90.63]°`) on the real bench.
Confirm the arm, the gripper, the camera and their cables stay clear.

**Step 3: execute slowly, one stage at a time.**
Relaunch Step 1 with `execute:=true scene_ready:=true velocity_scale:=0.1`. Set the
pendant speed slider to 20–30 %. Then:
```bash
scripts/cablebot.sh home-move
scripts/cablebot.sh demo -p execute:=true -p confirm:=true
```
Press Enter only when the RViz preview looks right and the path is clear.
`scripts/cablebot.sh motion-stop` (or Ctrl+C in the demo) stops the trajectory;
`motion-rearm` clears the stop latch. The first time, run
`-p "stages:=[home, approach]"`, then extend.

**Step 4: record evidence.**
```bash
ros2 bag record -o recordings/gateway2_path /joint_states /tf /tf_static \
  /display_planned_path /representative_path/status /motion/target_pose
```
Record a screen video of RViz and a phone video of the robot at the same time. Keep
the demo summary printout.

**If something fails**
* `Planning failed` on approach or move_to_pc: the target is unreachable or in
  collision. Check the port and cable frames in RViz, and reduce `pre_align_distance`
  or move the PC closer.
* Cartesian `fraction < 0.999`: a straight-line path hits a joint limit or collision.
  Check the TCP orientation and the `approach_height`.
* `Execution disabled or collision scene not validated`: relaunch with
  `execute:=true scene_ready:=true`.
* `Required simulation collision object missing`: the scene loader has not finished,
  or MoveIt restarted. Relaunch.
* The robot does not move although "Executed" is reported: the External Control
  program is not playing on the pendant.
* `Trajectory execution failed/stopped` with "Controller is taking too long to execute
  trajectory" in the move_group log: an old launch still has MoveIt's duration
  monitoring on. The pendant speed slider makes real moves slower than planned. Real
  mode now disables that check; rebuild `cablebot_bringup` and relaunch.
