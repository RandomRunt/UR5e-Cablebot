# Cablebot robot and table description

This populated package adds a simulation table and an optional custom-tool stub
to upstream `ur_description` UR5e. It does not replace UR driver calibration.

- `urdf/cablebot_sim.urdf.xacro`: UR5e + reference table visual.
- `urdf/end_effector_stub.xacro`: replace this with your own measured tool/CAD.
- `config/simulation_scene.yaml`: reference table collision box and four boundary
  boxes copied numerically from Burger Bot; IDs `table`, `backWall`, `sideWall`,
  `frontWall`, `ceiling`, all in `world`. See [provenance](THIRD_PARTY.md).
- `config/initial_positions.yaml`: fake-only folded initial joint state, not a
  command to move any real robot home.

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
