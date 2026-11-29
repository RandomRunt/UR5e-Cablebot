# Cablebot robot and table description

This package adds the Cablebot gripper, PC/backplate/port/cable frames, a
simulation table and an optional custom-tool stub to upstream `ur_description`
UR5e. It does not replace UR driver calibration.

- `urdf/cablebot.urdf.xacro`: single model used by the UR driver's
  robot_state_publisher, MoveIt, the motion endpoint and RViz. Args:
  `end_effector` (none/stub/gripper), `table_visual`, `workcell`, `show_cable`,
  `gripper_config`, `workcell_config`. The launch file bakes them into a generated
  wrapper because `ur_control.launch.py` forwards only UR arguments to xacro.
- `urdf/cablebot_gripper.xacro` + `config/gripper.yaml`: CAD housing visual
  (`meshes/gripper/end_effector_housing.stl`, exported from
  `gripper/CAD/CustomEndEffectorHousing.step`, bolted to the UR 50 mm PCD),
  housing and jaw-envelope collision boxes, `gripper_tcp`. Jaw envelope and TCP
  are **placeholders until measured**. `EndEffectorMountInsert.step` is not
  modelled: its assembly position in the CAD export is ambiguous.
  The gripper body is drawn from the team's CAD (`gripper/STL`, copied to
  `meshes/gripper/`: back/front housing, servo, spur gear); its placement
  (`cad_visual` in `gripper.yaml`) is fitted to the collision boxes, not measured.
  The two fingers (`left_finger.stl`, `right_finger.stl`) are not in the model:
  the `gripper_visual` node in `cablebot_bringup` publishes them as mesh markers
  on `/cablebot/gripper`, slid open or closed by the last gripper command.
  Visual only; collision is still the boxes.
- `urdf/cablebot_workcell.xacro` + `config/workcell.yaml`: `pc_case_link`,
  `pc_backplate`, `port_usb_a`, `port_rj45` (+z = insertion direction),
  `cable_pick` with a USB-A cable visual, and calibrated camera mounts only. The
  same file feeds the `pc_case`/`backplate` MoveIt world objects.
  **Placeholders until measured**; see `docs/MOTION_PLANNING.md`.

- `urdf/cablebot_sim.urdf.xacro`: UR5e + camera-free reference table visual.
- `urdf/end_effector_stub.xacro`: replace this with your own measured tool/CAD.
- `config/simulation_scene.yaml`: reference table collision box and four boundary
  boxes copied numerically from Burger Bot; IDs `table`, `backWall`, `sideWall`,
  `frontWall`, `ceiling`, all in `world`. See [provenance](THIRD_PARTY.md).
- `config/initial_positions.yaml`: fake-only initial joint state (the motion home
  pose, below the ceiling), not a command to move any real robot home.

`simulation_scene:=auto` enables this setup in fake mode and disables it in real
mode. `simulation_scene:=false` restores the upstream empty-arm setup and startup
pose. The scene loader applies obstacles to `/apply_planning_scene`; RViz shows
actual MoveIt collision objects. The motion endpoint refuses to plan/execute if
any required simulation object is missing. Scene load does not set `scene_ready`
or enable execution. Relaunch if MoveIt restarts; this loader applies once.

For home planning, use `scripts/cablebot.sh sim` (or the fully configured
`pickup` entrypoint). The table and safety
boxes now load automatically. Their dimensions describe the reference team's
workbench, not measured Cablebot deployment geometry. The table visual includes
CAD details; collision checking uses its coarse reference box plus safety boxes,
not every detail of the CAD. These software obstacles are not certified robot
safety planes or physical stop functions.

## End-effector stub

Use `scripts/cablebot.sh sim end_effector_stub:=true tcp_link:=gripper_tcp` to display an orange **unmeasured**
80×80×120 mm collision/visual box fixed to `tool0`, with a placeholder
`gripper_tcp` 120 mm away; this command plans to that placeholder TCP. Default remains `tool0` with the stub disabled.
Only the stub-to-`wrist_3_link` mounting contact is excluded in the generated SRDF
(as adjacent physical links across zero-geometry flange/tool frames); the rest of
the arm, table and boundary collision checks remain active.
The stub has no moving jaws, servo simulation, accurate inertia or measured TCP;
it does not respond to gripper commands. It is rejected in real mode.

Replace the stub's body/collision geometry and mounting/TCP transforms from your
actual gripper measurements. Do not copy the reference burger-gripper CAD or use
these placeholder dimensions for physical pickup. A real deployment model needs
its own validated launch/model and matching planning scene; the built-in real
bringup continues to use the upstream empty arm.

## Editing the table visual

The default visual is `meshes/table/Table_camera_free.obj`. It removes the
reference depth camera, its overhead cable and the two camera mounting/bracket
parts; the table, aluminium support frame, monitor and other wires remain. The
original `Table.obj` and shared `Table.mtl` are retained. To restore the original
appearance, change the mesh filename in `urdf/cablebot_sim.urdf.xacro` back to
`Table.obj` and relaunch.

For further edits, work on OBJ groups in a mesh editor, preserving the coordinate
axes, metre scale, material-library reference and face winding. Export beside
`Table.mtl`, select the filename in the Xacro and rebuild this description package
if needed. Do not reset the object's origin or apply a new scene offset during
export. Restart simulation/RViz to reload the mesh. This visual-only edit does
not change `config/simulation_scene.yaml` or the MoveIt collision table/boundaries;
physical geometry changes need corresponding collision-model updates.
