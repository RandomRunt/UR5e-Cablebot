# Handoff: browser dashboard (for Claude Code on the ROS machine)

Written 2026-11-24 by Claude Code on a macOS machine without ROS; updated 2026-11-25 after the first
run on an Ubuntu 22.04 / Humble machine. **The simulation side has now been tested in a browser;
the real-robot side has not** (see "Status"). Read `AGENTS.md` (working agreement, status table,
progress log; the 2026-11-25 entry has the details) and `docs/PICKUP_TESTING.md` ("Browser
dashboard") first, and follow AGENTS.md's rule of adding a dated progress entry that records the
checks you actually ran.

If the user just wants to use the dashboard: do "Quick start", then hand over. Do not rerun the
whole simulation test plan unless something fails.

## The user's working preferences

- Plan before code: for anything beyond a small, obvious change, state the approach and the files
  you will touch, then wait for the go-ahead.
- Smallest change that does the job; no unrequested refactors, renames or extra files.
- No subagents unless asked. Bound slow shell commands with `timeout`.
- Goal for this work: **as much as possible in the browser** instead of terminals. The dashboard is
  reachable only on the machine running ROS (everything binds 127.0.0.1); keep it that way.
- The user chose to allow starting the **real** robot from the page, with the same checks as
  `scripts/cablebot.sh real-run`. On 2026-11-25 the user had all typed `RUN` confirmations removed
  (page and `real-run`); do not add them back unasked. Do not weaken the real-robot checks or the motion
  execution gates (`execute`, `scene_ready`, `pickup_orientation_calibrated`,
  `payload_geometry_configured`).

## Quick start (fresh machine)

1. Ubuntu 22.04 / ROS 2 Humble only (`scripts/env.sh` refuses anything else). Install and build:
   ```bash
   sudo apt install ros-humble-rosbridge-suite ros-humble-web-video-server   # + xvfb x11vnc novnc websockify for rviz_view:=true
   source /opt/ros/humble/setup.bash
   PYTHONNOUSERSITE=1 colcon build --symlink-install
   ```
   `apt` needs the user's sudo password: ask them to run it. If it waits on a dpkg lock, Ubuntu's
   unattended-upgrades is running; it continues by itself afterwards.
2. Real robot only: `config/local/bringup.yaml` is gitignored and machine-local. It must exist with
   the robot IP, calibration file, `gripper_serial` (Teensy by-id path), `gripper_interface: control`,
   and the operator settings `pickup_orientation_calibrated` / `payload_geometry_configured` set true
   **by the user after measuring** (never set them yourself). With `perception_detector: yolo`, the YOLO
   libraries go in `~/.local/share/cablebot_yolo` (`docs/PICKUP_TESTING.md`). The page's real-robot
   checks refuse to start otherwise.
3. Start the web stack and leave it running (a terminal tab or `setsid ... &` with output to `log/`):
   ```bash
   source /opt/ros/humble/setup.bash && source install/setup.bash
   scripts/cablebot.sh web
   ```
   Then the user opens http://localhost:8000 in a browser **on this machine**. Header badge "ROS"
   green and "no session" means it is up.
4. In the page: header Sim or Real → Start. The workspace map (page background) fills in and the cameras
   appear only while a session runs, about 10-15 s after Start. Stop ends the session; STOP ALL stops motion and mission.

## Branches

| Branch | What |
|---|---|
| `web/dashboard` | Dashboard v1: panels, rosbridge, camera streams, RViz via Xvfb + noVNC |
| `web/launcher` (this one, newest) | + start/stop sim or real robot from the page header; one-screen layout; 2026-11-25 fixes; top-down workspace map instead of RViz; fast-forwarded to `Revised_Motion_Rviz` c6359a7 |

Both are based on `origin/Revised_Motion_Rviz` a9ed86d (stage retries, `port_reverse_fallback`,
`port_flip_<type>`, contact descent without back-off). That base is **not** `ros2/staging`: it lacks
staging's 8413f7a (YOLO model `cablebot_perception/models/cablebot_yolo.pt`, `yolo_inference.py`,
`yolo_worker.py`, `yolo_scene.py`, their tests). Ask the user before merging branches.

## What was built

- `src/cablebot_bringup/launch/web.launch.py` (`scripts/cablebot.sh web`): `rosbridge_websocket`
  (9090), `web_video_server` (8080), `launch_manager`, `python3 -m http.server` for `web/` (8000),
  and with `rviz_view:=true` Xvfb `:99` + x11vnc (5900, `-localhost`) + websockify/noVNC (6080).
- `src/cablebot_bringup/cablebot_bringup/launch_manager.py`: `/launcher/start`
  (`cablebot_interfaces/srv/StartSession`), `/launcher/stop`, `/launcher/check_real`,
  `/launcher/status` (JSON; `ros2 topic echo` truncates it unless `--full-length`). Runs `cablebot.sh
  sim-mission`, or for real the same `pickup` command `scripts/run_mission.sh real` uses. Checks live
  in `session_checks.py` (no ROS imports, `tests/test_session_checks.py`).
- `src/cablebot_bringup/web/`: plain ES modules, no build step, roslib 1.4.1 vendored.
  `js/panel.js` (Group/Panel: collapse, maximise, visibility callbacks), `js/ros.js` (reconnect,
  promise service calls), `js/session.js` (session state, robot-program check), one file per panel in
  `js/panels/`, layout in `js/main.js`. Layout (user's design, 2026-11-24): header = Sim|Real, velocity,
  Start/Stop, STOP ALL; one screen below (must fit 1080x720) = workspace map background, cameras stacked on the
  left, Mission control top right; everything else (Detections, Wrist force, Gripper commands, FSR,
  Session details, ROS log) under Debugging below the fold. The user removed the UR robot panel (the
  pendant handles power/brakes/protective stops) and the Arm motion panel (Reset all / Continue rearm motion).
- Workspace map (`js/panels/workspace.js`, user's request 2026-11-25, replaces RViz to save CPU): top-down
  canvas of the planning scene (`/get_planning_scene` every 2 s), `/cablebot/markers` and
  `/representative_path/targets` drawn like RViz (confidence labels, arrows, outlines, lifetimes),
  `/motion/target_pose`, and the gripper x-y with z as text from the new 5 Hz `tcp_pose` node
  (`/dashboard/tcp_pose`, started by `web.launch.py`). Page sessions run `launch_rviz:=false` unless
  `web.launch.py rviz_view:=true` (then the old Xvfb/noVNC RViz view). **Next feature the user wants:**
  click a cable and a port on the map to choose which goes where; not started (objects are drawn as
  hit-testable items so selection can be added). **Done 2026-11-25:** click cable → port → Confirm
  (`/mission/select`, `SelectTarget.srv`), closed ports with red crosses, conflicts stop and ask to
  choose again (`cablebot_mission/targets.py`, `tests/test_targets.py`); not yet run against the real
  mission (only the fake bridge).
- Camera panels: topic picked per panel (remembered per browser). `/yolo/debug_image` (Camera A
  default) needs the real YOLO node, so it is blank in the default sim; `/depth/debug_image` (Camera B
  default) is the `cable_pose_estimator` overlay; `/camera/camera/color/image_raw` is the plain D435.

- Mission control (2026-11-26): Next stage, Insert one cable, Insert all cables, Continue (after a
  failure or Stop), Reset all, Stop. Automatic resets (`/mission/next_cable` between cables, stage
  retries, box rescans) and Continue keep the closed ports; Reset all is the manual full reset
  (workspace reset by hand). Ports within `closed_port_clearance` (0.075 m) of a closed port are
  skipped and drawn with a dashed red ring; without a map choice the leftmost free port (map) is
  taken. Checked against the mock mission in a browser; not yet with the simulation or robot.

## Status (2026-11-25, simulation only)

Passed: web stack (all five ports on 127.0.0.1 only, page, noVNC 1.0.0 with the existing URL
parameters, Xvfb), Sim Start/Stop from the header, RViz as page background, both camera streams
(after the fix below), Mission Next stage (`home` OK, failure display with reason), Detections,
Session details, ROS log. rosbridge accepted the `pkg/srv/Type` / `pkg/msg/Type` strings.

Fixed: `js/panels/camera.js` URL-encoded the topic (web_video_server does not decode `%2F`, so no
panel ever streamed) and lacked `qos_profile=sensor_data` (best-effort D435 colour never streamed).
`js/panels/force.js` skips non-finite wrenches.

Open, waiting on the user's decision:
- **Sim wrist-force chart nearly empty**: about 95 % of `/force_torque_sensor_broadcaster/wrench`
  messages in sim are fake-hardware NaN, so with the 50 ms rosbridge throttle a finite stand-in value
  reaches the page about every 6 s. Real robot unaffected (one publisher). Options: unthrottled
  subscription (more traffic, also on the real robot) or no NaN from the fake broadcaster in sim.
- **Stop sometimes force-kills**: RViz ignores SIGINT on every stop (launch escalates to SIGTERM
  after 5 s); in one of three stops `ros2_control_node` did too, the stop passed `stop_timeout` (8 s)
  and the page showed "Session did not stop; killed" (exit -9). No processes were left in any stop.
  Recommended: raise `stop_timeout` (launch_manager parameter) to about 15 s.
- (Resolved by the map: the background now always shows the grid, base and reach circle.)

Not tested: stages after `scan_workspace` (the default sim layout fails the scan, the known
2026-11-18 issue, not a dashboard fault), the 1080x720
layout, and everything real-robot below.

Note: `python3 -m http.server` sends no `Cache-Control`, so after editing `web/` the browser may keep
old modules; reload with Ctrl+Shift+R (or `fetch(url, {cache: 'reload'})` from the console).

## Processing speed (the user's main concern)

Browser side measured on the Mac (AGENTS.md 2026-11-25 performance entry): the page uses about 10 % of
one core, its JavaScript about 3 %. The ROS machine is where it matters. Measure there, with a sim
session started from the page, before and after `scripts/cablebot.sh web rviz_view:=true`:
```bash
top -b -d 5 -n 3 | grep -E 'rosbridge|web_video|rviz2|Xvfb|x11vnc|websockify|python3|move_group|sim_d435|cable_pose'
```
Expected: no `rviz2`, `Xvfb`, `x11vnc`, `websockify` with the default. Then check the map still shows the
table, walls, box, ports, cables and the gripper (`ros2 topic hz /dashboard/tcp_pose` about 5 Hz).
If `rosbridge_websocket` is high, see the throttle idea in that AGENTS.md entry; ask the user first.

## Remaining test: the real robot (only with the user present)

Hand on the e-stop, pendant speed slider low; real mode defaults to velocity scale 0.1. Keep
`scripts/cablebot.sh real-run` in a terminal as the fallback if the page misbehaves.

1. Debugging → Session details → Run real-robot checks; every check must pass (fix the config or
   devices, never the checks).
2. Header → Real → Start, then Next stage / Insert one cable (no typed confirmations); the page refuses if
   the robot program is not running.
3. Watch Camera A (`/yolo/debug_image`) and B (`/depth/debug_image`) against the real scene, the
   wrist force panel (real values at rest about -1 N), and STOP ALL / Stop behaviour.

## Known issues outside the dashboard (from a code review on 2026-11-24)

- `config/local/bringup.yaml` on the user's Mac was stale (webcam keys, `port_locator`), which
  `pickup.launch.py` rejects as unknown settings; check the one on this machine. The real config
  needs `gripper_interface: control` (the default `action` sends MOVE, which the firmware always
  refuses).
- Force-sensed insertion is work in progress by the team. When the gripper is turned for insertion,
  pushing into the port is along `tool0` **y**, not z (90 deg TCP yaw and `port_grasp_rpy` pitch);
  the grasp-descent code reads `force.z`.
- FSR grasp testing was scheduled for 2026-11-24; `FORCE_CONTACT_ENABLED` / `CONTACT_THRESHOLD_ADC`
  in `firmware/teensy_gripper/gripper_config.h` and `require_force_contact` depend on its result.
  The dashboard's Gripper → FSR telemetry panel (raw ADC, peak hold) is meant for that test.
- Values still marked `[MEASURE]`: TCP offset (`gripper.yaml`), `plug_tip_offset`,
  `payload_dimensions`, D435 mount (`workcell.yaml`), and `ur5e_calibration.yaml` holds nominal
  values.
- `tests/test_bringup_config.py` imports ROS `launch`: run it in a sourced Humble shell.

## Ideas the user may want next (ask first)

- Mission parameters from the page (e.g. `port_offset`, `port_flip_<type>`, velocity) via rosapi.
- Bag recording start/stop from the page (`scripts/record_session.sh`).
- Showing `/display_planned_path` progress or per-stage timings.

## RViz window with page-started sessions (2026-11-27)

A session started from the page (also `web-real`) now opens the normal RViz application in its
own window on the desktop; the page itself is unchanged. `scripts/cablebot.sh web desktop_rviz:=false`
turns it off (workspace map only). `rviz_view:=true` (RViz inside the page) still takes priority.
RViz costs CPU on this VM; if detections go stale under load, turn it off.
