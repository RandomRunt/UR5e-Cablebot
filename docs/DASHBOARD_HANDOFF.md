# Handoff: browser dashboard (for Claude Code on the ROS machine)

Written 2026-11-24 by Claude Code on a macOS machine **without ROS**. Nothing below has run against
ROS 2, the robot, the cameras or RViz. Your job: build it, test it, fix what breaks, then keep
implementing. Read `AGENTS.md` (working agreement, status table, progress log) and
`docs/PICKUP_TESTING.md` ("Browser dashboard") first, and follow AGENTS.md's rule of adding a dated
progress entry that records the checks you actually ran.

## The user's working preferences

- Plan before code: for anything beyond a small, obvious change, state the approach and the files
  you will touch, then wait for the go-ahead.
- Smallest change that does the job; no unrequested refactors, renames or extra files.
- No subagents unless asked. Bound slow shell commands with `timeout`.
- Goal for this work: **as much as possible in the browser** instead of terminals. The dashboard is
  reachable only on the machine running ROS (everything binds 127.0.0.1); keep it that way.
- The user chose to allow starting the **real** robot from the page, with the same checks and typed
  `RUN` confirmations as `scripts/cablebot.sh real-run`. Do not weaken those gates or the motion
  execution gates (`execute`, `scene_ready`, `pickup_orientation_calibrated`,
  `payload_geometry_configured`).

## Branches

| Branch | What |
|---|---|
| `web/dashboard` | Dashboard v1: panels, rosbridge, camera streams, RViz via Xvfb + noVNC |
| `web/launcher` (this one, newest) | + start/stop sim or real robot from the page header; one-screen layout |

Both are based on `origin/Revised_Motion_Rviz` a9ed86d (stage retries, `port_reverse_fallback`,
`port_flip_<type>`, contact descent without back-off). That base is **not** `ros2/staging`: it lacks
staging's 8413f7a (YOLO model `cablebot_perception/models/cablebot_yolo.pt`, `yolo_inference.py`,
`yolo_worker.py`, `yolo_scene.py`, their tests). Ask the user before merging branches.

## What was built

- `src/cablebot_bringup/launch/web.launch.py` (`scripts/cablebot.sh web`): `rosbridge_websocket`
  (9090), `web_video_server` (8080), `launch_manager`, `python3 -m http.server` for `web/` (8000),
  and with `rviz_view:=true` Xvfb `:99` + x11vnc (5900, `-localhost`) + websockify/noVNC (6080).
- `src/cablebot_bringup/cablebot_bringup/launch_manager.py`: `/launcher/start`
  (`cablebot_interfaces/srv/StartSession`, new), `/launcher/stop`, `/launcher/check_real`,
  `/launcher/status` (JSON). Runs `cablebot.sh sim-mission`, or for real the same `pickup` command
  `scripts/run_mission.sh real` uses. Checks live in `session_checks.py` (no ROS imports,
  `tests/test_session_checks.py`).
- `src/cablebot_bringup/web/`: plain ES modules, no build step, roslib 1.4.1 vendored.
  `js/panel.js` (Group/Panel: collapse, maximise, visibility callbacks), `js/ros.js` (reconnect,
  promise service calls), `js/session.js` (session state, typed RUN gate), one file per panel in
  `js/panels/`, layout in `js/main.js`. Layout (user's design, 2026-11-24): header = Sim|Real, velocity,
  Start/Stop, STOP ALL; one screen below (must fit 1080x720) = RViz background, cameras stacked on the
  left, Mission control top right; everything else (Detections, Wrist force, Gripper commands, FSR,
  Session details, ROS log) under Debugging below the fold. The user removed the UR robot panel (the
  pendant handles power/brakes/protective stops) and the Arm motion panel (Mission Reset rearms motion).

## Test plan (do in this order, simulation first)

1. Install and build (Ubuntu 22.04 / Humble only; `scripts/env.sh` refuses anything else):
   ```bash
   sudo apt install ros-humble-rosbridge-suite ros-humble-web-video-server xvfb x11vnc novnc websockify
   source /opt/ros/humble/setup.bash
   PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select cablebot_interfaces cablebot_bringup
   ```
   `StartSession.srv` is new, so `cablebot_interfaces` must be rebuilt.
2. Offline tests: `/usr/bin/python3 tests/test_session_checks.py`,
   `/usr/bin/python3 tests/test_cli_routing.py`, `/usr/bin/python3 tests/test_bringup_config.py`.
3. `scripts/cablebot.sh web`. Expect the dashboard URL in the output and no errors from rosbridge,
   web_video_server, launch_manager, Xvfb, x11vnc, websockify. Open http://localhost:8000 in a
   browser **on this machine**. The header badge should read "ROS" (green); the header should show "no
   session".
4. Header → Sim → Start. Check: `log/sim_session_*.log` grows; RViz appears as the page background (if not, check `DISPLAY` in the status, the Xvfb socket `/tmp/.X11-unix/X99`, and GLX in
   Xvfb); Mission shows `next: home`; cameras: `/depth/debug_image` and
   `/camera/camera/color/image_raw` stream (`/yolo/debug_image` needs the real YOLO node).
5. Mission: Next stage once (home), then Run to end. In sim there are no RUN prompts. Watch stages,
   Detections, RViz and the log. Then Stop session and confirm every child process exits
   (`ps -ef | grep -E 'ros2|rviz|move_group'`).
6. Things most likely to need fixing:
   - rosbridge type strings: the page uses `pkg/srv/Type` / `pkg/msg/Type`; if Humble's rosbridge
     rejects a form, switch in `js/ros.js` callers.
   - `web_video_server` QoS: the D435 raw image is best-effort; if it does not stream, that is why.
   - noVNC URL parameters (`vnc.html?autoconnect=true&resize=scale&reconnect=true`) differ between
     noVNC versions; Ubuntu 22.04 ships 1.0.0.
   - RViz window size on the virtual screen: Xvfb is 2560x1440, the RViz config is 2560x1381; no
     window manager runs there.
   - `/rosout` volume: `port_detector.py` prints every detection (stdout, not rosout), but check
     the log panel keeps up.
   - Session stop: the session runs in its own process group (`start_new_session`); confirm
     SIGINT shuts down `ros2 launch` cleanly within `stop_timeout` (8 s).
   - The wrist force panel: in sim, `sim_d435` should publish a stand-in wrench; the fake
     hardware broadcaster publishes NaN on the same topic.
7. Only with the user present, the real robot: Debugging → Session details → Run real-robot
   checks, then header → Real → Start. Expect the RUN prompt before HOME and again after `scan_workspace` (showing the detected
   cable and box). Real-run's default velocity scale is 0.1.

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

## Ideas the user may want next (ask first)

- Mission parameters from the page (e.g. `port_offset`, `port_flip_<type>`, velocity) via rosapi.
- Bag recording start/stop from the page (`scripts/record_session.sh`).
- Showing `/display_planned_path` progress or per-stage timings.
