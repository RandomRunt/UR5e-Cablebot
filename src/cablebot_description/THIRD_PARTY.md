# Reference provenance

`meshes/table/Table.obj` and `Table.mtl` are copied unchanged from
[jacobRaw/MTRN4231_burger_bot](https://github.com/jacobRaw/MTRN4231_burger_bot),
commit `2978263ea83b0ee9cd9fb49e23a5c799b5f3a8c2`,
`src/robot_description/meshes/`. The README credits Riley Hackett for table CAD
and Reynold Chu for robot/environment visualisation. The reference package's
license field says `TODO: License declaration`; no new license is asserted for
these reference assets. Cablebot's MIT license does not relicense them.

The table mesh origin/collision-box dimensions are transcribed from that commit's
`src/robot_description/urdf/table.urdf`. The four safety-box sizes/positions/IDs
are transcribed from `setupCollisionObjects()` in
`src/moveit_path_planner/src/moveit_path_planning_action.cpp`.
Other simulation wiring and the optional end-effector stub are Cablebot code.
No burger-gripper mesh, tool transform or camera calibration was copied.

## Camera-free derivative used by default

`meshes/table/Table_camera_free.obj` is derived from the retained original
`Table.obj`. Removed groups: `Body1:6` (depth camera), `Body13` (overhead camera
cable), and `Body1:5` / `Body2` (the two upper mounting/bracket parts). The
aluminium support frame (`Body1:4`), table, monitor and remaining cabling are
retained. Face vertex indices were compacted; surviving vertex coordinates,
materials and face winding are unchanged. The derivative uses the unchanged
`Table.mtl`; source attribution/license status above also applies to it.
