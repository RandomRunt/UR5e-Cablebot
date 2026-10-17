# Cablebot: connector pickup and insertion with MoveIt 2

MTRN4231 Group A-3: use a UR5e and a double rack-and-pinion gripper to pick up a USB-A or Ethernet (RJ45) connector, carry it to a PC fixture, and insert it into a known matching port. HDMI is optional extension 1; USB-C is optional extension 2. The motivating use case is cable connection in warehouses and office buildings; the first prototype uses a controlled fixture.

**Status:** ROS 2 Humble / Ubuntu 22.04 packages now include a simple, manually stepped pickup-and-transfer mission, marker-based webcam/D435 perception, a MoveIt motion debug endpoint, and mock/Teensy serial gripper control. Insertion remains unimplemented. Real pickup requires measured camera/TCP calibration, a validated collision scene, and working Teensy motor/sensor firmware.

**Start here:** [Pickup mission and independent debugging guide](docs/PICKUP_TESTING.md). It includes mock tests, all eight mission stages, separate camera/gripper/path-planning commands, calibration, Teensy protocol and GNOME terminal scripts.

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
scripts/cablebot.sh mock    # terminal 1: synthetic inputs/hardware only
scripts/cablebot.sh next    # terminal 2: run one stage; repeat eight times
```


[Original system architecture](system_architecture.drawio.png) · [Editable original diagram](system_architecture.drawio)

The original diagram is a broader proposal and has not been regenerated. The updated minimal architecture below is the current design reference.

## 1. Recommended approach

Implement a mission controller that sequences cables and a manipulation state machine with **coarse webcam localisation, local RGB-D pickup perception, and model-based port targeting**. Keep the camera drivers and gripper hardware interface separate; use MoveIt 2 for collision-aware motion.

### Camera roles and operating assumptions

| Input | Required role | Output / constraint |
|---|---|---|
| Webcam | Observe the workspace and generate Waypoint 1 above the cable and Waypoint 2 in front of the port area | Calibrated coarse robot-frame poses with safe orientation and clearance; neither is the final grasp or insertion pose |
| RGB-D camera | At Waypoint 1, classify USB-A versus RJ45 and localise the rigid connector housing / gripping spot | Connector type, 3D grasp pose, mating axis/roll, timestamp and pose quality |
| Fixture URDF + registration | Supply known port locations and orientations relative to the PC fixture | Port ID/type and full pose in the robot frame; no live port detector is required for the fixed-fixture baseline |
| Joint, wrench and gripper feedback | Check execution, retained grip, insertion progress and contact | State transitions depend on measurements, not just command completion |

The webcam needs calibrated intrinsics/extrinsics and a known table plane, known fixture geometry, or another scale reference to turn image locations into robot-frame waypoints. A pixel centre alone is insufficient. Choose waypoint height, standoff and tool orientation from validated configuration, and reject unreachable or obstructed goals.

Camera mounting is not yet specified. A wrist-mounted depth camera must see the connector from Waypoint 1; a fixed depth camera must cover the pickup region at sufficient resolution. Calibrate its transform in either case and check gripper occlusion and usable depth range.

The minimal baseline assumes a stationary, registered PC fixture, repeatable connector presentation with enough cable slack, and accessible USB-A/RJ45 ports. Different computer orientations are supported only when their fixture pose is known or re-registered. Arbitrary orientation detection and visual port refinement are extensions. The current camera allocation closes the perception loop at pickup; **port alignment is model-based**, with measured motion/contact feedback during insertion. If visual insertion feedback is a requirement, add a usable camera view at Waypoint 2 and a local alignment observation there.

### Architecture assessment

**The scaffold retains the original diagram’s package decomposition. Its webcam-to-port-pose branch changes to workspace waypoints for the fixed-fixture baseline.**

| Original element | Recommendation for this workflow |
|---|---|
| Webcam → `port_perception_pkg` → `/port_pose` | Replace with workspace localisation → `/workspace_waypoints`; provide both waypoints to the task controller |
| RGB-D → `cable_perception_pkg` → `/cable_pose` | Keep; include connector type, full grasp pose, mating orientation and quality |
| Static frames / PC-port configuration | Keep; load fixed port offsets from the fixture URDF and supply the measured base-to-fixture transform |
| UI → mission controller → manipulation controller | Retain the diagram names: `ui_pkg` → `mission_pkg` → `manipulation_pkg`; mission sequences cables, manipulation owns each pickup/insertion |
| Separate connection verifier | Retain `verification_pkg` for seating checks; continuous stop/contact monitoring remains in `manipulation_pkg` |
| MoveIt → UR driver / ros2_control; gripper interface | Keep; include fixture collision geometry and attach the held connector during carry |
| Feedback only into the verifier | Feed joint/controller status, wrench and grip state directly into the running task's monitoring and stop/cancel path |
| YOLOv26 label | Treat detector choice as an implementation option; use the simplest classifier/pose estimator that works for the controlled pickup setup |

```mermaid
flowchart LR
    W[Webcam + calibration] --> P[Workspace perception]
    UI[ui_pkg] -->|execute_task| MI[mission_pkg]
    MI -->|manipulate_cable| T[manipulation_pkg]
    T -->|verify_connection| V[verification_pkg]
    P -->|Waypoint 1 and Waypoint 2| T
    D[RGB-D camera] --> C[Cable perception]
    C -->|Type + connector/grasp pose + quality| T
    U[Fixture URDF + base-to-fixture registration] --> F[Port frames / TF]
    F --> T
    S[Fixture and tool collision geometry] --> M[MoveIt 2]
    T -->|Plan and execute| M
    M --> R[UR driver + ros2_control]
    R --> A[UR5e]
    T --> G[Gripper interface + MCU]
    G --> H[Rack-and-pinion gripper]
    R -->|Joint state + wrench + execution status| T
    G -->|Measured grip state| T
    T -->|Cancel / stop active motion| R
```

The URDF provides geometry and fixed transforms; it does not itself estimate the fixture placement or automatically populate MoveIt's world collision scene. Publish the registered frames and explicitly load the fixture obstacles. MoveIt's [planning scene](https://moveit.ai/documentation/concepts/) represents obstacles and attached objects; [robot_state_publisher](https://index.ros.org/r/robot_state_publisher/) publishes model transforms.

### Expected robot behaviour

1. Validate calibration, fixture registration and controller state; start at home.
2. Use the webcam to generate Waypoint 1 above the selected cable and Waypoint 2 in front of the port area. Validate both as clearance poses.
3. Plan and travel to Waypoint 1; stop and acquire RGB-D data.
4. Classify the connector as USB-A or RJ45, localise the gripping spot and estimate the connector orientation. Reject uncertain results.
5. Plan to pre-grasp, approach the gripping spot, close the gripper and confirm pickup.
6. Attach the connector in the collision scene, lift clear and return to Waypoint 1 with the held geometry included in planning.
7. Travel to Waypoint 2 along a collision-aware route with sufficient cable slack.
8. Select an available matching port by ID/type and read its registered URDF pose. Calculate pre-insert and seated TCP goals using the actual connector-in-gripper transform.
9. Plan to pre-insert, validate alignment, and insert slowly with bounded travel, time and force monitoring. Verify seating before releasing.
10. Release and update the scene. Move upwards a small validated distance only once the jaws are open and clear of the seated connector, then retreat backwards to Waypoint 2. If upward motion would snag the housing, latch or cable, clear the connector along the port normal first.
11. Mark the port occupied, choose the next cable and regenerate stale waypoints, or return home.

Use OMPL for free-space transitions and short checked Cartesian segments for grasp approach, lift, alignment, insertion and retreat. Waypoints constrain useful staging locations; the planner still determines the intervening route. On failure, stop, verify stationary state, withdraw along the insertion axis if engaged, then re-observe/re-register as appropriate with a finite retry limit.

`MoveGroupInterface` supports pose/joint goals, planning, execution and planning-scene interactions. Start from the official [Move Group C++ tutorial](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html).

## 2. Bring up the robot model and controllers first

Choose one ROS 2 distribution and matching MoveIt 2 / UR driver releases for the team. Record those versions in the repository before writing code against their APIs; linked `main` documentation can differ from an installed release.

Before implementing the task:

- Load the UR5e calibration extracted from your physical robot.
- Add the gripper, fingers and any wrist-mounted camera to the robot description, with collision geometry.
- Define a fixed `gripper_tcp` link at the point your motion targets control.
- Configure the arm planning group, end-effector link, joint limits and controller action namespace in your MoveIt configuration.
- Calibrate the camera-to-robot transforms and the gripper TCP offset.
- Confirm that RViz agrees with the real robot, fixture and tool placement.

Use the upstream driver/configuration as the starting point. On the Linux ROS machine, after installing and sourcing the matching packages:

```bash
# Inspect arguments in YOUR installed release.
ros2 launch ur_robot_driver ur_control.launch.py --show-args
ros2 launch ur_moveit_config ur_moveit.launch.py --show-args

# Example real-robot bringup: replace both values with your setup.
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e \
  robot_ip:=192.168.0.10 \
  kinematics_params_file:=/absolute/path/to/ur5e_calibration.yaml

# In a second sourced terminal, start the upstream MoveIt example.
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e

# Inspect the actual controller and interface names.
ros2 control list_controllers
ros2 action list -t
ros2 topic list -t
```

The real robot needs the External Control setup described by UR. Check the driver log for a matching calibration. The upstream MoveIt launch is a bringup check; the task needs your extended gripper/fixture model. Mock hardware can test interfaces and planning, but cannot validate gripping or insertion contact. See [UR driver startup](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/usage/startup.html) and [MoveIt integration](https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/usage/move.html).

## 3. Define the frames before calculating motion targets

Use one documented frame convention throughout perception and motion planning. Suggested frames:

| Frame | Definition |
|---|---|
| `base_link` | Common robot reference frame; transform to MoveIt's planning frame if different |
| `pc_box` | Registered pose of the PC fixture |
| `pc_side_<id>` | Reference frame for a particular port-bearing face |
| `port_<id>` | Origin at the port mouth; **+Z points into the socket**, X/Y span the opening |
| `gripper_tcp` | Tool frame controlled by the planner |
| `connector_tip` | Origin at the leading mating tip; **+Z points forwards along insertion** |
| Camera optical frames | Calibrated image/depth coordinate frames |

Only publish a transform as static when the physical relationship is fixed. Port offsets relative to a rigid fixture can be static; an estimated fixture pose that changes should have a single updating publisher. A wrist camera has a fixed tool-to-camera transform but moves relative to the robot base.

### Convert a connector goal into a gripper goal

Let `T_A_B` be the pose of frame B expressed in A; multiplication composes transforms. Use full rigid transforms, not position offsets in the world frame.

```text
T_base_tcp_goal = T_base_connector_goal * inverse(T_tcp_connector)
```

`T_tcp_connector` is the connector's pose relative to the gripper after grasping. It includes the distance from the TCP to the tip AND the connector's orientation in the jaws. Estimate or calibrate it; update it after gripping if the actual grasp differs from the nominal one.

For a port with inward-pointing +Z:

```text
T_base_connector_preinsert = T_base_port * TransZ(-stand_off) * R_mate
T_base_connector_seated   = T_base_port * TransZ(insert_depth) * R_mate

T_base_tcp_preinsert = T_base_connector_preinsert * inverse(T_tcp_connector)
T_base_tcp_seated   = T_base_connector_seated   * inverse(T_tcp_connector)
```

Here `R_mate` is a rotation-only transform defining the connector's correct mating roll in the port frame. With the chosen axes, aligned insertion directions both point along +Z. `insert_depth` is measured from the port mouth to the seated position of the connector-tip origin.

Implement this calculation with `Eigen::Isometry3d` or equivalent. Display the port, connector tip and TCP axes in RViz before commanding motion. A correct port position with an incorrect tip offset will still produce a failed insertion.

## 4. Build the collision scene

Add the table, PC fixture, camera mounts and other fixed obstacles to the planning scene. At pickup, represent the connector as a collision object. After the physical grip is confirmed, attach it to the gripper link and allow contact only with the intended finger/touch links. Wait for the scene update before planning the carry motion.

MoveIt supports attached objects and a pair-based Allowed Collision Matrix. See [MoveIt collision concepts](https://moveit.ai/documentation/concepts/) and the [object attachment example](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html#attaching-objects-to-the-robot).

For this fixture, use two modelling rules:

1. **Include the held connector's protruding tip and body.** A collision-free gripper path can still drive the connector into the PC.
2. **Model the opening used for insertion.** One solid cuboid representing the entire PC blocks the desired insertion path. Use wall primitives around the opening or appropriate collision meshes. If intended mating contact needs an exception, isolate that socket as a separate collision object and limit the exception to that socket and connector during insertion. Keep the rest of the PC collidable.

Treat the flexible cable separately from the rigid connector. An attached rigid mesh does not model cable sag or tension. For the first prototype, support the cable in a known clear region with sufficient slack, and constrain the carry route so it cannot wrap around the box or robot.

## 5. Implement the pickup

1. Detect the connector type and estimate its 3D pose. A detection box alone does not define the mating axis or roll; use depth with connector geometry, keypoints, or a known pickup fixture.
2. Select a grasp on the rigid connector housing that leaves the tip exposed and preserves clearance from the PC at full insertion.
3. Calculate a pre-grasp pose offset along the gripper approach direction.
4. Plan to pre-grasp with the connector and environment in the scene.
5. Open the gripper; permit only the intended finger/connector contact for the grasp approach; execute a short Cartesian approach.
6. Close the gripper and check jaw separation plus available load/current/presence feedback. Command completion alone is not a grasp measurement.
7. Attach the connector collision object, lift clear of the pickup surface, and confirm that it remained held.
8. Measure or refine `T_tcp_connector` before carrying it to the PC.

Acquire this observation while stationary at Waypoint 1. Start with one connector presented in a repeatable holder. Add arbitrary cable pickup after this sequence works consistently.

## 6. Return to Waypoint 1 and travel to Waypoint 2

After confirming pickup, lift clear and return to the webcam-generated Waypoint 1. Then plan to Waypoint 2 in front of the target port area. Recheck both poses with the held connector attached: a pose reachable by an empty gripper may be obstructed after pickup.

```text
lift_clear → Waypoint 1 → optional carry_clearance → Waypoint 2 → stop → resolve_model_port_pose
```

Use OMPL for these free-space transitions. Introduce validated clearance poses if the direct route is unsuitable. Waypoint 2 must leave room to orient the connector and reach the pre-insert pose. No port observation is required there for a registered fixed fixture; reserve camera visibility only if adding visual alignment later.

During development, inspect the full arm motion in RViz, including elbow clearance and wrist rotation. Try alternative reachable staging poses or IK solutions when a side is difficult to reach. Prefer a short, untwisted cable route. Rotate the connector while there is clearance, then reserve small orientation corrections for the final alignment.

A minimal **free-space planning fragment**, inside an initialized and spinning ROS 2 application, is:

```cpp
// arm is a configured MoveGroupInterface; goal is a PoseStamped.
// tcp_link and scaling factors come from your validated configuration.
arm.clearPoseTargets();
arm.clearPathConstraints();
arm.setStartStateToCurrentState();
arm.setMaxVelocityScalingFactor(travel_velocity_scale);
arm.setMaxAccelerationScalingFactor(travel_acceleration_scale);
arm.setPoseTarget(goal, tcp_link);

moveit::planning_interface::MoveGroupInterface::Plan plan;
if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
  return false;

// Validate the plan against task constraints before execution.
return arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
```

This fragment is not an insertion controller. Keep ROS callbacks running during execution so observations, cancellation and contact monitoring can still be processed.

## 7. Resolve the known port pose at Waypoint 2

Store each socket as a fixed port frame in the fixture URDF, including its mouth position and inward insertion axis. Keep port ID, connector type, occupancy and insertion profile in task configuration. Select the requested compatible unoccupied port; do not infer the target from whichever socket is nearest.

```text
T_base_port = T_base_pc_box * T_pc_box_port_from_URDF
```

`T_base_pc_box` must come from a measured/calibrated fixed fixture placement or explicit registration. For a relocated/rotated PC, update this transform and collision geometry before planning; fixed offsets alone do not support unknown computer orientations. Give each TF child frame one publisher. Publish fixed model joints using `robot_state_publisher` and avoid duplicate static publishers.

Use `T_base_port` to calculate the pre-insert and seated TCP goals from section 3. Freeze the accepted fixture pose for each planned segment. If the fixture moves, stop and re-register before continuing.

For a later visual alignment extension, observe the fixture/port at Waypoint 2 using a camera with a clear view. Transform the observation at its timestamp, validate port identity and pose quality, and replan between corrections. This extension is needed to claim visual feedback for insertion; it is not part of the current minimal camera allocation.

## 8. Align outside the port

Move to the pre-insert pose with the connector tip still outside the opening. Check three errors in the port frame:

- **Lateral:** tip offset in X/Y.
- **Axis:** angular difference between connector and insertion direction.
- **Roll:** rotation about the insertion axis, including key/latch orientation.

Store mating orientations per connector type. USB-C may offer two mechanically equivalent rolls; USB-A and RJ45 require the appropriate keyed orientation. Select a grasp and mating roll that the whole arm can reach without twisting the cable.

For a stationary target, implement short Cartesian corrections first. With `computeCartesianPath`, require a complete path, validate joint continuity and endpoint error, and check collisions. A partial returned fraction is a planning failure for this task, not permission to execute the reachable portion. Verify trajectory timing and resulting tip speed; interpolation step size is a spatial resolution, not a speed command. API overloads vary by release. See the [MoveGroupInterface API](https://moveit.picknik.ai/main/api/html/classMoveGroupInterface.html).

If repeated visual corrections are needed, add MoveIt Servo for the pre-contact alignment stage. It provides Cartesian/joint command interfaces and collision/singularity handling; it does not itself decide whether the connector is aligned or seated. Use the command interfaces supported by the installed version. See [MoveIt Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html).

## 9. Implement insertion as a monitored operation

Start insertion only after the alignment errors pass experimentally established tolerances. Hold orientation and advance along the port's inward axis for a bounded distance. Configure speed, maximum travel, timeout, lateral-load limit and axial-load limit for each physical connector/port combination.

**A planned Cartesian trajectory is position control, not compliant insertion.** A small pose error can create contact before the expected seated depth. For the prototype, use short, slow segments with continuous contact monitoring. If reliable insertion requires accommodating contact, add a deliberately designed force/admittance controller or supported UR force mode after validating that control path.

The UR driver exposes controller-dependent force/torque and motion interfaces. Inspect your installed release and robot software before selecting a contact-control method. Stop the active motion, confirm the robot is stationary, and transfer command ownership explicitly when switching from trajectory execution to streaming or force control. Do not have independent controllers commanding the arm concurrently. See [UR controller modes](https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/usage/controllers.html).

The insertion supervisor should:

1. Establish the unloaded wrench baseline with the tool and held connector correctly accounted for.
2. Express force measurements in the port axes; account for torque reference-point changes when evaluating moments.
3. Monitor actual tip progress, axial/lateral load, grip state, controller status and elapsed time throughout motion.
4. Cancel and stop on excessive load, lost grip, unexpected obstruction or timeout. Verify the stop before any retreat.
5. Verify seating using measured insertion progress plus visual/mechanical evidence; add USB enumeration or Ethernet link status if the fixture is electrically functional.

Trajectory success does not prove a connection. A large force spike can mean the tip hit the wall. Log both the action result and the independent connection result.

On recoverable failure, withdraw along the insertion axis to clearance, recheck fixture registration and the connector-in-gripper transform, and recompute alignment. Obtain a fresh observation if visual refinement is enabled. Use a finite retry limit. Do not sweep sideways while the tip is still engaged. After verified seating, release, detach the connector from the gripper in the scene, keep it represented at its seated world pose, and retreat without pulling it out.

## 10. Package structure and interactions

Package names follow the draw.io diagram. `port_perception_pkg` retains its diagram name but now generates webcam staging waypoints. Hardware drivers (UR, MoveIt, RealSense) remain upstream dependencies rather than copied source.

```text
src/
  cablebot_interfaces/       # Shared actions, detection messages and verification service
    action/                 # ExecuteTask, ManipulateCable
    msg/                    # WorkspaceWaypoints, ConnectorDetection, PortDetection, GripperState
    srv/                    # VerifyConnection
  ui_pkg/                   # task_ui: explicit mission submission client
  mission_pkg/              # mission_controller: eight-step single-cable pickup/transfer
  manipulation_pkg/         # motion_controller: MoveIt plan/execute + payload/stop endpoints (C++)
    include/manipulation_pkg/task_modules.hpp  # Motion, scene, target and insertion module stubs
    src/motion_controller.cpp  # /motion/move, /motion/stop, /motion/held_connector
    src/manipulation_controller.cpp  # Future /manipulate_cable stub
  verification_pkg/         # connection_verifier: independent seating evidence
  webcam_pkg/               # webcam: calibrated image acquisition boundary
  port_perception_pkg/      # port_locator: webcam → Waypoint 1 and Waypoint 2
  depth_camera_pkg/         # depth_camera: D435 driver integration boundary
  cable_perception_pkg/     # Shared RGB-D perception (Python)
    cable_perception_pkg/
      cable_pose_estimator.py  # Shared image/depth subscriptions and output publishers
      connector_detector.py    # USB-A/RJ45 pose and grasp extension point
      port_detector.py         # Future visual port pose extension point
  static_frames_pkg/        # static_frames: calibrated fixture registration
  gripper_control_pkg/      # gripper_controller: disabled/mock/Teensy USB serial modes
  cablebot_description/     # Robot/tool/fixture model configuration placeholder
  cablebot_moveit_config/   # Planning configuration placeholder
  cablebot_bringup/          # Launch/configuration assembly
    launch/mock_mission.launch.py  # Runnable synthetic pipeline
    launch/mission.launch.py       # Mission only or optional mock backend
    launch/motion.launch.py        # Motion debug node with matching robot models
    launch/stubs.launch.py         # Historical scaffold launch
    config/README.md
```

| Producer / caller | Interface | Consumer / responsibility |
|---|---|---|
| `ui_pkg` | `/execute_task` — `ExecuteTask` action | `mission_pkg`: validate mission, sequence cables, maintain occupancy |
| `mission_pkg` | `/task_status` — `std_msgs/String` | `ui_pkg`: display mission progress (publishing TODO) |
| `mission_pkg` | `/manipulate_cable` — `ManipulateCable` action | `manipulation_pkg`: execute one cable pickup/insertion; return physical outcome |
| `webcam_pkg` | `/webcam/image_raw`, `/webcam/camera_info` | `port_perception_pkg`: calibrated coarse localisation |
| `port_perception_pkg` | `/workspace_waypoints` — `WorkspaceWaypoints` | `manipulation_pkg`: validate and use staging poses |
| RealSense driver via `depth_camera_pkg` integration | RGB, aligned depth and camera info | `cable_perception_pkg`: synchronise inputs and estimate connector geometry |
| `cable_perception_pkg` | `/cable_pose` — `ConnectorDetection` | `manipulation_pkg`: grasp and connector-to-tool target calculation |
| `static_frames_pkg` + model publishers | TF: registered fixture and fixed port offsets | Perception/manipulation: convert poses into the planning frame |
| `manipulation_pkg` | MoveIt planning/execution (TODO) | `move_group` → UR trajectory controller → UR5e |
| `manipulation_pkg` | `/gripper_command` — standard `GripperCommand` action | `gripper_control_pkg`: MCU commands and measured completion |
| UR/gripper drivers | Joint state, wrench, `/gripper_state` | Manipulation monitors motion continuously; verification evaluates seating evidence |
| `manipulation_pkg` | `/verify_connection` — `VerifyConnection` service | `verification_pkg`: independent result with a reason |
| `cable_perception_pkg` (future) | `/port_pose` — `PortDetection` | `manipulation_pkg`: optional validated refinement of the selected model port |

The table describes the complete intended architecture. The current pickup experiment is deliberately smaller: `mission_pkg` uses `/motion/move` (`MoveToPose` service), `/motion/held_connector` (`SetBool`), `/motion/stop` (`Trigger`) and `/gripper_command` directly, exposing `/mission/next`, `/mission/reset`, `/mission/stop` and `/execute_task`. There is no insertion, port occupancy management, release or multi-cable loop yet. `/manipulate_cable` and connection verification remain future-operation stubs. See the [testing guide](docs/PICKUP_TESTING.md) for the implemented contracts and step sequence.

**Depth-camera extensibility:** `depth_camera_pkg` is the acquisition integration boundary; the test scripts launch upstream `realsense2_camera`. `cable_perception_pkg` synchronises RGB/depth and implements a colour-label connector baseline. The independent `port_detector.py` extension point remains unimplemented; `enable_port_detection` defaults to false. Future visual port observations must be validated before replacing registered model targets.

**Configuration ownership:** models belong in `cablebot_description`, planner/controller configuration in `cablebot_moveit_config`, and deployment calibration/profile/waypoint settings in `cablebot_bringup/config`. Fill in measured values before adding hardware bringup. Driver topic names, especially wrench and RealSense topics, must be checked and remapped to the interfaces above. Do not duplicate TF publishers.

**Implementation style:** follow the supplied `~/4231SuppliedCode-main` C++ MoveIt/TF examples and Python camera/serial patterns. Motion and payload-scene operations live in manipulation; the current mission owns target resolution and pickup sequencing. Future insertion monitoring belongs in manipulation, and verification does not own robot motion. ROS callbacks for feedback/cancellation must remain responsive during execution, and only one motion-command owner may be active.

### Build and launch the historical scaffold

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch cablebot_bringup stubs.launch.py
```

`PYTHONNOUSERSITE=1` avoids a conflicting user-installed setuptools version observed on the development machine.

Install declared dependencies with your team's normal `rosdep` workflow if needed. Prefer `mock_mission.launch.py` for testing. The historical `stubs.launch.py` opens no robot, camera or serial hardware; its perception nodes wait for actual input/calibration. D435 mounting and the final tool/fixture geometry still need to be specified.

The following full insertion state machine is future work beyond the implemented pickup experiment; these helper names are not launchable commands:

```text
validate_models_transforms_and_controller()
waypoint_1, waypoint_2 = observe_and_validate_workspace_waypoints()
plan_and_execute(waypoint_1)
connector = observe_connector_with_rgbd()
grasp = choose_grasp(connector)
plan_and_execute_pregrasp(grasp)
cartesian_approach(grasp)
close_and_confirm_grip()
attach_connector_to_scene()
lift_and_check_grip()
refine_gripper_to_connector_transform()
plan_and_execute(waypoint_1)
plan_and_execute(waypoint_2)
target_port = select_compatible_unoccupied_port(connector.type)

for attempt in bounded_attempts:
    port = resolve_registered_urdf_port(target_port.id)
    goals = calculate_tcp_goals(port, measured_grasp_transform)
    plan_and_execute_preinsert(goals)
    align_and_validate_errors()
    outcome = insert_with_monitoring(goals)
    if outcome.seated and verify_connection():
        release_update_scene_and_retreat_to_waypoint_2()
        mark_port_occupied(target_port.id)
        continue_with_next_cable_or_home()
        return SUCCESS
    stop_and_confirm_stationary()
    if not recoverable(outcome):
        return FAILURE_WITH_REASON
    withdraw_to_clearance_and_revalidate_registration()

return RETRY_LIMIT_REACHED
```

Every helper needs explicit success/failure handling. All stages must honour cancellation; a cancelled or failed stage must not automatically advance to the next motion.

MoveIt Task Constructor is a useful later refactor for the pick/carry stages: use `MoveTo`/`Connect`, `MoveRelative`, and scene attachment stages. Keep the RGB-D observation at Waypoint 1 as an execution boundary, then build the pickup plan from the measured state. Its staged planning does not replace insertion feedback. See [MoveIt Task Constructor pick and place](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html).

## 11. Build and validate in this order

| Milestone | Implement | Evidence before moving on |
|---|---|---|
| 1 | Robot, gripper, fixture and TF in RViz | Model placement agrees with measured geometry |
| 2 | Carry a dummy attached connector to each PC side | Full arm and connector paths clear the fixture |
| 3 | Pick one connector from a repeatable holder | Grip is confirmed and measured tip offset is repeatable |
| 4 | Webcam waypoints, RGB-D pickup, URDF target; stop at pre-insert | Tip and port axes agree within measured tolerances |
| 5 | Insert into one sacrificial/test socket | Load/travel stop conditions work and seating is independently verified |
| 6 | Add other connector profiles and port sides | Each combination passes repeated trials, including recovery |

First implement **one fixed pickup location → one PC side → one port → pre-insert only**. This isolates frame and planning errors before adding contact and unconstrained cable detection.

Measure and save per profile: housing dimensions, grasp offset, tip transform, allowed mating rolls, standoff, insertion depth, alignment tolerances, motion limits, force limits and retry limit. Calibrate insertion depth and force thresholds separately for each supported connector type.

During trials, record port/connector poses, TF, joint states, wrench, gripper feedback and state transitions. Investigate failures by stage:

| Symptom | Check first |
|---|---|
| Wrist reaches the port but connector misses | `T_tcp_connector`, TCP link selection and calibration |
| Straight approach returns a partial path | Collision geometry, IK continuity and reachability |
| Carry motion hits the box in reality | Fixture registration, attached connector geometry and cable routing |
| Port moves in the robot frame during observation | Camera timestamp/TF consistency and duplicate frame publishers |
| Controller reports success but insertion failed | Independent seating criteria and actual tip progress |
| Connector jams despite a good image | Roll, lateral/axis error, tip offset and contact-control behaviour |

For later removal support, add a connector-specific release operation. RJ45 removal needs the retaining latch released before pulling; reversing the insertion trajectory alone is insufficient.

## 12. Single-slide presentation summary

### Proposed UR5e Connector Pickup & Insertion

**Goal:** connect USB-A and RJ45 cables to known PC-fixture ports. HDMI and USB-C are later extensions.

**Home → Webcam waypoints → Waypoint 1 → RGB-D grasp → Waypoint 1 → Waypoint 2 → URDF port → Insert → Verify → Release / clear / retreat → Repeat or home**

- **Webcam:** generate coarse pickup and port-area waypoints in robot coordinates.
- **Depth camera:** classify the connector and localise its grasp pose at Waypoint 1.
- **Port model:** use registered fixture URDF frames for socket location and orientation.
- **Motion:** MoveIt 2 plans with the fixture, gripper and held connector represented.
- **Feedback:** mission sequences cables; manipulation monitors execution/contact; verification checks seating, with bounded recovery.

**Baseline limitation:** fixed, registered fixture and model-based port alignment. Unknown PC orientation and visual insertion correction require added registration/perception.
