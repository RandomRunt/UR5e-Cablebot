# Cablebot: connector pickup and insertion with MoveIt 2

MTRN4231 Group A-3: use a UR5e and a double rack-and-pinion gripper to pick up a USB-C, USB-A or Ethernet connector, carry it to the correct side of a PC fixture, locate the matching port, and insert it.

**Status:** staging contains a runnable Ubuntu 22.04 / ROS 2 Humble implementation with seven packages, a 16-stage D435 mission, MoveIt planning, FSR gripper control and an optional YOLO26 class-association backend. Fake-hardware, rendered-camera and serial PTY checks have passed; physical pickup/insertion and deployment calibration remain unverified. The broader design proposals below are not all implemented. See [current commands and testing](docs/PICKUP_TESTING.md).

[Script examples and quick starts](scripts/README.md) · [System architecture](system_architecture.drawio.png) · [Editable diagram](system_architecture.drawio)

The diagram shows the current staging implementation. Edit the draw.io file, then run
`/usr/bin/python3 generate_architecture.py` to refresh both PNGs with embedded editable XML;
`/usr/bin/python3 generate_architecture.py --check` validates their consistency.

## 1. Recommended approach

Implement a state machine with **two planning phases separated by a new camera observation**:

1. Pick up the connector and move to a known viewing pose outside the required side of the PC.
2. Measure the port pose from that position, calculate the connector alignment, and perform the final approach and insertion.

Use a C++ ROS 2 node with `MoveGroupInterface` for the first implementation. Keep perception and gripper control in separate nodes. MoveIt supplies motion planning; your task controller decides which target to use and whether each physical operation succeeded.

| Stage | Suggested method | Completion condition |
|---|---|---|
| Move to pre-grasp | OMPL collision-aware planning | Execution succeeds and measured pose is acceptable |
| Approach connector | Short Cartesian segment | Gripper reaches grasp pose |
| Close gripper and lift | Gripper action, then Cartesian lift | Grip feedback confirms a retained connector |
| Carry around PC | OMPL through suitable clearance/viewing poses | Arm and held connector clear the box |
| Locate port | New camera observation while stationary | Correct port has a fresh, usable pose |
| Move to pre-insert | OMPL in free space, then short Cartesian alignment | Connector axis, roll and lateral position match the port |
| Insert | Bounded Cartesian motion with contact monitoring; add compliant control if needed | Seating criteria pass within travel/time/force limits |
| Release and retreat | Gripper action, then planned retreat | Connector remains seated and gripper clears the PC |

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

Start with one connector presented in a repeatable holder. Add arbitrary cable pickup after this sequence works consistently.

## 6. Move around the box and face the correct side

Store a coarse viewing pose for each accessible side of the PC. The pose must allow the camera to see the port area while keeping the held connector clear of the wall. For a fixed webcam, choose an arm pose that avoids occluding its view. For a wrist camera, calculate a tool pose that produces the required camera viewpoint.

Plan this sequence:

```text
lift_clear → carry_clearance → side_view_pose → stop → observe_port
```

Use OMPL for these free-space transitions. If a direct plan takes an unsuitable route, introduce validated clearance poses near the relevant corner or above the fixture, then plan each segment with collision checking. Do not connect points through the box with one straight Cartesian path.

During development, inspect the full arm motion in RViz, including elbow clearance and wrist rotation. Try alternative reachable viewing poses or IK solutions when a side is difficult to reach. Prefer a short, untwisted cable route. Rotate the connector while there is clearance, then reserve small orientation corrections for the final alignment.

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

## 7. Locate the port after reaching the viewing pose

Take a fresh observation after the arm stops. Identify the requested port, not just the nearest opening. Associate a persistent port ID, connector type, pose timestamp and pose-quality estimate with the result.

For the printed PC fixture, a practical initial method is to register the box or a fiducial on it, then transform measured CAD port offsets into the robot frame. Refine the target using visible port edges/keypoints where needed. RGB-only 3D pose estimation needs calibrated intrinsics and known geometry; depth is another input where reliable.

Transform camera observations using TF at the image timestamp, particularly for a moving camera. Reject observations with unavailable transforms, stale timestamps, the wrong port type or unresolved roll. Re-observe from another validated viewpoint if the connector or gripper hides the opening.

Use the new `T_base_port` to calculate the pre-insert and seated TCP goals from section 3. Freeze an accepted target for each planned segment; if observations show a material change, stop and replan rather than silently changing a running trajectory's goal.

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

On recoverable failure, withdraw along the insertion axis to clearance, obtain a new observation, and recompute alignment. Use a finite retry limit. Do not sweep sideways while the tip is still engaged. After verified seating, release, detach the connector from the gripper in the scene, keep it represented at its seated world pose, and retreat without pulling it out.

## 10. Suggested ROS 2 implementation structure

These are proposed files/packages, not existing launchable components:

```text
src/
  cablebot_description/       # UR5e extension: gripper, TCP, camera geometry
  cablebot_moveit_config/     # SRDF, kinematics, limits, planners, controllers
  cablebot_interfaces/        # ManipulateCable action, detections, verification
  manipulation_pkg/          # State machine and MoveIt planning helpers
  cable_perception_pkg/      # Connector pose and grasp estimate
  port_perception_pkg/       # PC/side/port registration
  gripper_control_pkg/       # Gripper commands and measured grip state
  verification_pkg/          # Seating / connection checks
config/
  connector_profiles.yaml   # Geometry, mating rolls, grasp and insertion limits
  pc_ports.yaml             # Port IDs/types and offsets from PC/side frames
  side_view_poses.yaml       # Reachable viewing and clearance poses
```

Make `/manipulate_cable` an action: it is a long-running operation needing feedback and cancellation. Include connector ID, port ID and operation in the goal; publish stage, retry count and diagnostic reason as feedback; return a physical success/failure result.

Represent connector and port observations with a stamped pose plus identity, type and quality information. The simple pose topics in the architecture diagram will need these additional fields or an associated detection message.

The state-machine logic should look like this; the function names are project helpers to implement:

```text
validate_models_transforms_and_controller()
connector = observe_connector()
grasp = choose_grasp(connector)
plan_and_execute_pregrasp(grasp)
cartesian_approach(grasp)
close_and_confirm_grip()
attach_connector_to_scene()
lift_and_check_grip()
refine_gripper_to_connector_transform()
plan_and_execute_side_view(target_port.side)

for attempt in bounded_attempts:
    port = observe_fresh_target_port(target_port.id)
    goals = calculate_tcp_goals(port, measured_grasp_transform)
    plan_and_execute_preinsert(goals)
    align_and_validate_errors()
    outcome = insert_with_monitoring(goals)
    if outcome.seated and verify_connection():
        release_update_scene_and_retreat()
        return SUCCESS
    stop_and_confirm_stationary()
    if not recoverable(outcome):
        return FAILURE_WITH_REASON
    withdraw_to_clearance_and_reobserve()

return RETRY_LIMIT_REACHED
```

Every helper needs explicit success/failure handling. All stages must honour cancellation; a cancelled or failed stage must not automatically advance to the next motion.

MoveIt Task Constructor is a useful later refactor for the pick/carry stages: use `MoveTo`/`Connect`, `MoveRelative`, and scene attachment stages. Keep the fresh port observation as an execution boundary, then build the next task from the measured state. Its staged planning does not replace insertion feedback. See [MoveIt Task Constructor pick and place](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html).

## 11. Build and validate in this order

| Milestone | Implement | Evidence before moving on |
|---|---|---|
| 1 | Robot, gripper, fixture and TF in RViz | Model placement agrees with measured geometry |
| 2 | Carry a dummy attached connector to each PC side | Full arm and connector paths clear the fixture |
| 3 | Pick one connector from a repeatable holder | Grip is confirmed and measured tip offset is repeatable |
| 4 | Move to side, detect port, stop at pre-insert | Tip and port axes agree within measured tolerances |
| 5 | Insert into one sacrificial/test socket | Load/travel stop conditions work and seating is independently verified |
| 6 | Add other connector profiles and port sides | Each combination passes repeated trials, including recovery |

First implement **one fixed pickup location → one PC side → one port → pre-insert only**. This isolates frame and planning errors before adding contact and unconstrained cable detection.

Measure and save per profile: housing dimensions, grasp offset, tip transform, allowed mating rolls, standoff, insertion depth, alignment tolerances, motion limits, force limits and retry limit. Do not use one insertion depth or force threshold for all three connector types.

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

**Goal:** autonomously connect USB-C, USB-A and Ethernet cables to a PC fixture.

**Detect → Grasp → Carry → Locate port → Align → Insert → Verify**

- **Detect & grasp:** YOLOv26 + depth estimate connector pose; close the gripper and confirm pickup.
- **Carry around the PC:** MoveIt 2 plans collision-free motion with the held connector included in the robot's collision model.
- **Locate & align:** observe the target port from a clear viewing pose; use calibrated camera/tool transforms to align the connector tip and orientation.
- **Insert:** advance along the port axis with slow Cartesian motion and force/travel monitoring.
- **Verify & recover:** confirm seating/connection, release and retreat; on failure, withdraw, re-estimate and retry within a set limit.

**Control approach:** MoveIt 2 handles motion planning; the ROS 2 task controller coordinates perception, gripper feedback and insertion monitoring.
