# Pickup and transfer: incremental testing

> Gateway 2 motion planning, gripper/PC model, RViz and the real UR5e path test: see [MOTION_PLANNING.md](MOTION_PLANNING.md).

The mission is driven by the eye-in-hand D435 only: it scans from home, picks the cable, stops above the port box, checks the ports, inserts and returns home (see [MOTION_PLANNING.md](MOTION_PLANNING.md) section 1b). The webcam was removed on 2026-11-04. The tests below build up to that step by step. Test on a stationary table.

See the [editable system diagram](../system_architecture.drawio) and
[PNG preview](../system_architecture.drawio.png) for package/node and interface details.

There are three independent boundaries:

```text
D435 -> cablebot_perception -> /cable_pose, /port_box_pose, /port_pose -> cablebot_mission
                                                          | /motion/move
                                                          v
                                                    cablebot_motion -> MoveIt -> UR
                                                          | /gripper_command
                                                    cablebot_gripper -> Teensy
```

`cablebot_mission` sequences the experiment. `cablebot_motion/motion_controller` owns planning/execution and the held-connector collision proxy. This prototype uses direct motion/gripper endpoints to keep each test decoupled; `/manipulate_cable` remains a reserved future interface; its old controller scaffold and the unused verification package were removed.

## Package migration (2026-10-24)

The workspace now has seven packages: `cablebot_description`, `cablebot_interfaces`, `cablebot_perception`,
`cablebot_mission`, `cablebot_motion`, `cablebot_gripper` and `cablebot_bringup`.
For an existing checkout, move generated `build/`, `install/` and `log/` outside
this workspace, open a clean Humble terminal and rebuild. Do not source the old
overlay during this build. This prevents obsolete package indexes from shadowing
the new layout. Local node-parameter YAML files remain compatible.

The old full manipulation/UI/verification/static-frame nodes and empty deployment packages
were removed. `cablebot_description` supplies fake-mode table visuals and reference collision boxes.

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

Perception uses `cv_bridge`, OpenCV, `message_filters` and `tf2_ros`. The D435 hardware additionally needs the upstream `realsense2_camera` package. Firmware uses ArduinoJson 7. No model weights are needed.

### Simulation of the full mission (no devices)

Runs the fake UR5e, RViz, a **rendered** D435, the real perception code, a mock gripper
and the mission. It tests logic, frames and motion, not real camera behaviour.

```bash
source scripts/env.sh
scripts/cablebot.sh sim-run   # one command: starts everything and runs the whole mission on its own
# Or step by step:
scripts/cablebot.sh sim-mission
# Another layout: cable x,y,plug direction (deg), box x,y,long-side direction (deg)
# scripts/cablebot.sh sim-mission sim_scene:=0.30,0.20,45,0.50,0.30,60 sim_cable_type:=rj45
```

In another sourced terminal, run `scripts/cablebot.sh next` once per stage, or
`scripts/cablebot.sh run` for all of them. Keep the cable and box in the home view,
about x 0.19-0.73 m and y -0.24-0.48 m in `base_link`.

### Integrated mission, RViz and the real D435

Install the Humble UR driver/MoveIt configuration and `realsense2_camera` dependencies, then
build the workspace. Do not run a second acquisition process on the camera.

```bash
source scripts/env.sh
scripts/cablebot.sh pickup bringup_config:="$PWD/config/local/bringup.yaml"
```

### YOLO perception (teammate's model, `vision/yolo` branch)

`perception_detector: yolo` (set in `config/local/bringup.yaml`) runs the YOLO node
(`yolo_detector`, the teammate's code with only its topics renamed to `/yolo/*`) next to
`cable_pose_estimator`, which converts its camera-frame detections to the `base_link` topics the
mission reads. YOLO gives the cable and port type and position; the depth image still gives the
port box (or `depth_box: false`: the box from the two ports) and the plug direction. Watch
`/yolo/debug_image` (RViz panel "YOLO detections", or `ros2 run rqt_image_view rqt_image_view`).

What RViz shows: the green box, cable and port markers are live detections and disappear
1 s after detection stops. With `static_port_box: false` (the local real config) there is no port
box in the planning scene until the mission detects one, and the fixed `cable_pick`/`port_*`/`pc_*`
frames are replaced by live `detected_cable`, `detected_port_box` and `detected_port_<type>` TF frames; the demo (`scripts/cablebot.sh demo`)
needs `static_port_box:=true`. Every 5 s `cable_pose_estimator` logs what it processed and
published, for example `YOLO detections in 0` (YOLO sees nothing) or `dropped for missing camera TF`.

One-time install on each machine. ultralytics and CPU-only PyTorch go in a private folder that
only the YOLO node uses, so ROS and the system Python are unchanged (about 850 MB):

```bash
curl -fsSL https://bootstrap.pypa.io/get-pip.py -o /tmp/get-pip.py
/usr/bin/python3 /tmp/get-pip.py --target ~/.local/share/pipboot   # only if python3 has no pip
T=~/.local/share/cablebot_yolo
PYTHONPATH=~/.local/share/pipboot /usr/bin/python3 -m pip install --no-cache-dir --target $T \
  --index-url https://download.pytorch.org/whl/cpu --extra-index-url https://pypi.org/simple \
  torch torchvision "numpy<2"
# --no-deps, or pip fetches the multi-GB CUDA PyTorch again:
PYTHONPATH=~/.local/share/pipboot /usr/bin/python3 -m pip install --no-cache-dir --no-deps --target $T \
  ultralytics ultralytics-thop tqdm polars
```

Simulation check of the YOLO path (the trained model does not detect rendered images, so a
labelled ground-truth stand-in publishes `/yolo/*` instead):

```bash
scripts/cablebot.sh sim-run perception_detector:=yolo sim_fake_yolo:=true
```

### Force-guarded grasp (finger tips on the table)

With `contact_descent: true` (all configs), `approach` stops `contact_start_height` (20 mm) above the
expected table contact, takes the resting wrist force (UR5e `/force_torque_sensor_broadcaster/wrench`,
force z), then descends slowly (`contact_velocity_scale` 0.005) until force z drops by
`contact_force_threshold` (4 N; real rest noise about 0.3 N, a light press 10-15 N). It stops as soon as
the force changes and grips right there, with no further motion (`contact_backoff` 0; set it in metres to lift
slightly before gripping). Only the fingers may touch the `table` object during that
descent (`/motion/table_contact`). It fails without gripping if there is no contact within
`contact_search_depth` (8 mm) below the modelled table, or if contact comes more than
`contact_early_margin` (6 mm) above it (a finger on the cable). The log shows
`Finger tips on the table at TCP z ... (+/-x mm from the model)`. In simulation `sim_d435` stands in for
the force sensor. First real trial: no cable, low speed slider, hand on the e-stop.

### Two (or more) port boxes in view

Every box-sized block in the depth image is reported (`/port_box_pose`, one message per box). The
mission uses the box nearest the robot base (the shortest reach), takes the port only from that box
and adds every other box to the planning scene as an obstacle (`port_box_2`, ..., 2 cm larger than
measured). If the approach to the box in use cannot be planned, it tries the next nearest box
before the home-and-rescan of `box_rescans`. The log shows `2 port boxes in view; using box 1 ...`.

Which box (since 2026-11-26): once the close-up of the cable has fixed its type, the mission uses the
nearest box that showed an open port of that type at the scan (`Using port box 2: it has the open
usb_a port`), or the box holding the port chosen on the map. Above the box, the close-up's port
labels are the truth: each port is what most close-up frames call it. A port chosen on the map that
turns out to be the other type is replaced by the nearest open port of the right type on that box.
If the box shows ports but no open one of the right type, the mission does not insert: it goes home
with the plug, scans again and goes to the nearest other box with a right port
(`... home and scan for the nearest usb_a port (1/2)`, counted in `box_rescans`); with no such box it
fails with that reason.

One plug per multi-port box (`single_use_box_ports: 3`): after an insertion into a box that shows
three or more ports (the row of seven RJ45 ports), all its other ports are closed (`box used`,
crossed out on the map) and later cables go to another box. A box with fewer ports (one USB-A, one
RJ45) keeps its other port open. `Reset all` opens everything again; 0 switches the rule off.

- Each box must be completely inside the camera view at home and stand apart from the other:
  boxes that touch read as one block of the wrong size and neither is detected. Leave a gap
  of a few centimetres.
- A box partly outside the image is not detected, so it is not an obstacle either.
- Simulation: add `x,y,yaw` per extra box to `sim_scene`, e.g.
  `sim_scene:=0.40,0.25,0,0.52,0.05,0,0.55,0.40,0`.
- Simulation, more cables: `sim_extra_cables:=x,y,yaw_deg,type` per extra cable, comma separated, e.g.
  `sim_extra_cables:=0.50,0.165,0,rj45,0.50,0.24,-8,rj45` (three cables with the one in `sim_scene`).

### Finding the cable (YOLO misses, wire out of view, scan fallback)

- What the D435 sees from home (sim TF): the camera sits at about x 0.64, y 0.15, z 0.61 and sees
  about x 0.41-0.87 m, y -0.27 to 0.57 m in `base_link` (pendant y -410 to -870 mm, x -270 to
  570 mm). Put the plug and about 10 cm of its wire inside that area.
- Plug direction: matched geometric cable; if none, the direction of the cable-coloured pixels
  around the YOLO plug, pointing away from the wire (`local_plug_direction`).
- YOLO sees no cable for `yolo_max_age`: the geometric cable is published instead
  (`geometric_cable_fallback`, type = YOLO type last seen there, else `default_connector_type`).
- Nothing usable from home: the scan looks again from `scan_fallback_offsets` (10 cm lower, then
  10 cm lower and 15 cm toward the robot), keeping what it already found.
- The `cable_pose_estimator` 5 s line counts cables with direction, fallback directions and
  geometric cables used.
- `real-run` now runs without prompts: it powers on the robot and sends the program if needed,
  counts down 5 s and runs the whole mission. There are no typed RUN prompts any more (removed
  2026-11-25 at the user's request, here and in the dashboard).
- YOLO and mission `min_confidence` 0.3 (was 0.5).

### FSR grip check

With `fsr_grip_check: true` (and `gripper_interface: control`) the mission reads the gripper's FSR
from `/gripper/telemetry`: once with the jaws open before `close_gripper`, again `fsr_settle` (0.5 s)
after CLOSE, and again after `lift`. The value is the raw ADC count (0-4095), not a force.

- `fsr_grip_threshold: 0` (current value, nothing measured yet): the readings are only logged, e.g.
  `FSR after closing: 812 raw ADC (jaws open: 4); fsr_grip_threshold 0, not checked`.
- To set it: run a few picks, note the "after closing" value with a plug held and with the jaws
  closed on nothing, and set `fsr_grip_threshold` between the two.
- With a threshold set: a reading below it after CLOSE opens the gripper and fails the stage
  (`no plug in the gripper`), which the stage retries repeat; below it after the lift fails `lift`
  (plug dropped). No valid FSR telemetry also fails the stage.

**Closing until the FSR threshold** (`gripper_controller`, `close_until_fsr: true` in the local
config): CLOSE first goes to `close_angle_deg` (60), then keeps closing in `close_step_deg` (2 deg)
steps, one per second, until the FSR reaches `fsr_close_threshold` (700 raw ADC, from the held USB-A
readings 713 / 1062). It stops closing when the reading has not changed by more than
`fsr_change_adc` (10) for `fsr_stall_time` (1 s, i.e. one step; `fsr_contact_time` 3 s while the reading is
still below `fsr_contact_adc` 30, because a narrow plug such as the RJ45 only reaches the pad a few
degrees past the close angle), whatever the reading is, and puts the servo back
at the angle of the last change; it never goes past `close_limit_angle_deg` (35, NOT MEASURED: check
that the jaws and servo tolerate it). CLOSE never fails for a low reading; the result is logged, e.g.
`Gripper: CLOSE: FSR unchanged: stopped closing; FSR 3 raw ADC (threshold 700), servo 60.0 deg`.
With this in use the mission's own `fsr_grip_threshold` is 0 (readings logged, no stage failure), so
an empty gripper carries on to the port box.

The firmware's own contact detector (`FORCE_CONTACT_ENABLED`) stays off: it releases the servo on
contact, so the jaws would stop holding.

### Force-verified insertion and port search

With `insertion_force_check: true` only the wrist force sensor decides whether the plug is in.
At `align_height` (plug pointing down) the mission takes the resting force, converts the sensor
reading into the vertical push-back in `base_link` and presses down slowly
(`insertion_velocity_scale` 0.003) until the push-back passes the stop force (`insertion_stop_force_usb_a` 25 N, `insertion_stop_force_rj45` 35 N since 2026-11-26), at most
`insertion_first_reach` (10 mm) past the expected seat, and never deeper than the collision model
allows (the log says "Press limited ..."). The real tip height is not measured, so heights are
judged relative to the contacts, not absolutely:

- moved at least `insertion_entry_travel` (3 mm) after the first resistance (2 N): in the port, seated;
- stopped right at the first resistance: the plug is on the box surface. Port search: up 2 mm,
  sideways on a `insertion_search_step` (1 mm) grid out to `insertion_search_fine_radius` (2 mm), then
  every `insertion_search_coarse_step` (2 mm) out to `insertion_search_radius` (8 mm; 56 tries), nearest
  first, pressing each time; seated when it stops about `insertion_depth` (10 mm, +/-
  `insertion_seat_tolerance`) below the surface, or goes that deep without the stop force;
- no contact at all, or no hole in the search area: lift out, fail (not retried).

When the search finds the hole, the log gives the shift and the `port_offset` to set so that the
next run starts there (the same session already reuses it). A plug inserted from the robot side
(`PLUG TURNED 180 DEG`) is usually upside down and is not found by the search. Each search
press takes about 2-3 s (sim). The grip-to-tip distance is `plug_tip_offset` - `grasp_tip_shift`.

### Second look from straight above the port (`refine_port`)

After `observe_ports` (camera centred above the box) the arm moves sideways so the camera is straight
above the chosen port and looks again. Seen at an angle, a depth error at the port (its opening is a
hole) moves it sideways; from straight above it does not. The log shows what changed:
`Port from straight above: (0.5430, 0.3808), +2.0, +3.8 mm from the box view`, then the new insertion
target. Only x and y change. If the second look is more than `port_refine_max` (12 mm) away, the move
is blocked or nothing is detected, the first position is kept with a warning. `port_refine: false`
removes the extra look; `port_refine_height` lowers the camera for it (0 = same height as the box view).
`port_offset` and `port_offset_outward` are still added on top: if the log shows the refinement
already supplies the correction they were set for, set them to 0.

### Depth camera at the insertion

The idea: with the plug in a port the D435 sits at a fixed place relative to the box, so the depth
it reads there should repeat. The mission listens to the aligned depth image during `insert` only.

- `insertion_depth_record: true`: just before the first press it logs `Depth before the press: ...`
  and, after every insertion the force check accepts, `Depth with the plug in the port: ...`, and
  appends that reading to `insertion_depth_history` (`~/.ros/cablebot_insertion_depth.jsonl`, one
  JSON line per insertion: plug type, side, centre depth, a 3 x 3 grid of depths, the camera's
  viewing direction, the shift the search found).
- References are kept per plug type and per insertion side (far / robot): USB-A and RJ45 never share
  one.
- `insertion_depth_correct: false` (default): the log shows the difference from the history but
  nothing moves. Set it to `true` to start the press shifted along the camera's viewing direction by
  that difference. It is applied only with at least `insertion_depth_min_samples` (3) stored
  insertions of that type and side, a history that repeats within `insertion_depth_max_spread`
  (1.5 mm), a difference of at most `insertion_depth_max_correction` (5 mm) and a camera that looks
  sideways at that pose; otherwise the log says why not. The force check and the search are unchanged.
- Before switching it on, read a few `Depth ...` lines: the "before" and "in the port" readings of
  good insertions should agree within a millimetre or two, and the `valid` percentage should be high
  (the D435 reads nothing closer than roughly 10 cm).
- A wrongly accepted insertion puts a wrong reading in the history: delete that line from the file.

### Stage retries

If a mission stage fails, the mission controller tries it again up to `stage_retries` times (3, so 4
attempts in total, `retry_delay` 1 s apart, motion latch rearmed before each retry), both in
`sim-run`/`real-run` and with `next`. Each retry shows as `stage: '<stage> (retry n/3: <reason>)'`.
After the last attempt the mission fails with `<stage> failed after 4 attempts: <reason>`. There is
no retry after `/mission/stop`, a cancel or Ctrl-C. A retry repeats the stage from where the robot
is: for example a failed `insert` descends again from where it stopped. Set `stage_retries: 0` to
fail on the first error.

Exception, after the pick (`move_fixture`, `move_insert`, `pre_insert`): when the move is refused at
planning (collision with the box, no reachable pose, blocked straight line) the same plan would
fail the same way, so it is not retried. The robot goes home with the plug, waits `home_wait`,
rescans the box (`scan_fallback_offsets` apply), updates the scene and starts again at
`move_fixture`, at most `box_rescans` (2) times; the log shows how far the box moved. After that the
mission fails with `<stage> blocked after 2 rescans ...`. Execution failures still use the retries.

### Insertion offset and plug orientation

The mission logs `<type> port at (...), insertion target (...)` and `Inserting <type> from the far|robot side`.

- Offset: if the plug tip arrives beside the opening, measure the gap from the tip to the
  opening centre in `base_link` (x away from the robot, y to its left) and set
  `mission_controller: port_offset: [dx, dy]` (metres). It applies to every port.
- Orientation: the plug's keying (USB tongue, RJ45 latch) is not detected. The mission inserts
  from the far side of the port. If a plug type arrives the wrong way round, set
  `port_flip_<type>: true` (it then comes from the robot side). Keying also depends on how the
  cable lies on the table (latch up or down), so lay each cable the same way every time.
- `port_reverse_fallback` (true in the configs): the far side is tried first; only if it is out of
  reach (box farther than about x 0.6 m) is the plug inserted from the robot side, turned 180 deg,
  and the log says `PLUG TURNED 180 DEG`. Keyed plugs then usually arrive upside down; the force
  check lifts them out. Place the box centre at about x 0.50-0.60 m to insert from the far side.

### Browser dashboard (instead of terminals)

One command for the real robot: `scripts/cablebot.sh web-real [bringup_config:=PATH] [velocity_scale:=0.1]`
(`scripts/web_real.sh`). It checks the dashboard's apt packages, starts the web stack (output in
`log/web_*.log`), points the dashboard at the real config (default
`config/local/bringup_motion_test.yaml`, else `config/local/bringup.yaml`), runs the real-robot
checks, starts the real session and opens http://localhost:8000. Like `real-run`, it then waits for
the robot and collision scene, and powers on the UR5e, releases the brakes and sends the robot program
only if the program is still not running (pendant in Remote Control); a robot that is already on is
left alone. The arm moves only from the page's Mission control
(Next stage / Insert one cable / Insert all cables / Continue). Ctrl-C stops the session and the web stack. Never run on the robot or with the dashboard packages installed (2026-11-25).

```bash
sudo apt install ros-humble-rosbridge-suite ros-humble-web-video-server   # once
sudo apt install xvfb x11vnc novnc websockify                             # optional: only for rviz_view:=true
scripts/cablebot.sh web                        # then open http://localhost:8000
```

Layout: the header holds Sim | Real, the real-robot velocity scale, Start / Stop for the session
and STOP ALL (`/motion/stop`, `/mission/stop`, `/gripper/stop`). Below it, one screen (fits
1080x720) shows a top-down workspace map as the background, the two camera streams stacked on the left (topic chosen
in each header) and Mission control top right (stages, Next stage / Insert one cable / Insert all
cables, Continue / Reset all / Stop).
Everything else is under Debugging further down: Detections, Wrist force, Gripper commands, FSR
telemetry, Session details (real-robot checks, log tail) and the ROS log. Panels collapse or
maximise (Esc restores); collapsed cameras stop streaming. UR power/brakes/protective stops are
handled on the pendant.

Start launches the session through `launch_manager`: `cablebot.sh sim-mission`, or the same
`pickup` launch as `real-run` with `config/local/bringup.yaml`, execution enabled, velocity scale
0.1 by default, and no RViz (`launch_rviz:=false`; the map replaces it). Real starts only when every `real-run`
check passes (Session details shows them). Starting never moves the arm; unless a page-started
simulation is running, Next stage and the Insert buttons refuse while the UR reports its robot program is
not running (no typed confirmations). Stop calls
`/motion/stop` and `/mission/stop`, then Ctrl-C to the session; stopping `web` also stops it. A
launch started from a terminal still works (its RViz opens on the desktop as usual); the page
then treats it as real for that check and refuses Start while it runs. The motion execution
gates are unchanged.

Mission control buttons (2026-11-26):
- Next stage: one `/mission/next` (with its stage retries).
- Insert one cable: stages until the current cable is finished; on a finished cable it first calls
  `/mission/next_cable` (the automatic reset: back to the scan, closed ports and everything learnt
  kept). Insert all cables repeats that until the scan finds no pickable cable (from the second
  cable on) or no free port of the cable's type among the ports it sees, then goes home
  ("complete: all cables done"). Both ask once before moving (`confirm()`).
- Continue (shown after a failure or Stop): `/mission/continue` clears the failure, rearms motion,
  detaches the held plug from the planning scene and starts the next cable from home; closed ports
  stay. Remove any plug left in the gripper or half inserted first.
- Reset all: `/mission/reset`, the manual reset, asks first: forgets closed ports, the choice and
  the sequence, for a workspace reset by hand (plugs pulled out).
- The status shows "cable n, m inserted". Everything listens on 127.0.0.1 only.

- Workspace map (looking down on base_link, x up, y left; grid 0.1 m; flat light-brown table
  surface, everything to scale in metres): MoveIt planning-scene objects (polled every 2 s from
  `/get_planning_scene`: table edge, port box; the safety walls are not drawn), ports from
  `/port_pose` at their true opening size (USB-A blue, RJ45 yellow), everything else on
  `/cablebot/markers` and `/representative_path/targets` drawn like RViz (detections with their
  confidence labels, grasp/port arrows, cable outlines; markers expire with their lifetime), the
  `/motion/target_pose` crosshair, and the gripper from `/dashboard/tcp_pose` (dark grey: x-y marker,
  heading, z as text; grey when older than 1.5 s). `tcp_pose` is a 5 Hz node started by `web`.
  Hover for coordinates, scroll to zoom, drag to pan, double-click or Fit to reset. Not drawn: the
  arm links and planned trajectories. Markers in frames other than base_link/world are skipped
  (counted in the map legend).
- Choosing the pair: click a cable, then a port of the same type, then Confirm (map bar above the
  legend) -> `/mission/select`. The scan then takes the detected cable nearest that point and
  `observe_ports` the port nearest the chosen one; the choice lasts one cycle (cleared at
  `return_home`); Clear drops it. Without a choice the mission picks as before (nearest cable, an
  open port of its type: the leftmost one on the map, i.e. largest base_link y). Choices are refused
for closed ports, ports too close to a closed one and plugged-in cables. A pair picked on the map but not yet
confirmed is confirmed automatically when a mission button is pressed (refused or half-made picks stop
the start with the reason); refused choices are logged by the mission (`Choice refused: ...`).
A cable whose connector head YOLO does not recognise is still shown (dashed grey ring, from the dark-cable
geometry) and can be chosen: the mission then takes it as the type of the chosen port. Without a
choice the mission never picks such a cable. If the close-up above a chosen cable still shows no
connector head, the robot does not pick it: it opens the gripper, goes home and asks for a new choice.
Ports and cables on the map are tracked by position, not by the detector's per-frame id, so a
dropped detection no longer moves a label or a pick to another port.

**Home button** (`/mission/home`): opens the gripper and moves to home now, outside the stages. A
cable in progress is abandoned (next run starts at `home`, then the scan; filled ports kept). It is
refused while a stage is running: press Stop first. The `home` stage also opens the gripper before
moving; the rescans from home with a plug held do not. Since 2026-11-26 a pair
chosen by hand is taken as correct whatever the vision labels the cable and the port: differing
labels are allowed (the page only notes it), and the mission inserts into the chosen port. Type-dependent
settings (insertion stop force, port flip) follow the cable's close-up label.
- Re-checks: label disagreements no longer stop a chosen pair. Only a chosen port that is now
  closed, or too close to a filled one, stops the stage (no retries, not a
  failure) and the map asks to choose again; after Confirm the mission continues from `home` (cable
  not gripped) or `observe_ports` (cable held). No disagreement, no stop. Topic `/mission/targets`
  (JSON: selection, closed ports, conflict); `/task_status` has `choice` while waiting.
- Closed ports (red cross): released into by the mission, or seen with a same-type cable head within
  `closed_port_distance` (1 cm; paused while the gripper holds a plug, so the carried plug over its
  target does not count). The mission never inserts into or picks a cable from a closed port, nor
  uses a port within `closed_port_clearance` (0.075 m) of one: the gripper body spans about
  +/-60 mm along the port row just above the box top while inserting (estimate from `gripper.yaml`;
  with the 7-port RJ45 box at about 24 mm pitch only every fourth port is usable). Such ports are
  greyed with a dashed red ring on the map. Closed ports survive stage retries, the next cable and
  Continue; only Reset all opens them again. The geometric detector ignores the box area, so the vision rule needs
  YOLO perception.
- `rviz_view:=true` brings back the old RViz view: Xvfb `:99` + x11vnc + noVNC, page sessions start
  RViz there (lighter `cablebot_dashboard.rviz`), and the map legend's RViz button opens it.
- Ports: page 8000, rosbridge 9090, camera streams 8080, noVNC 6080 (launch arguments `port`,
  `rosbridge_port`, `video_port`, `novnc_port`; the page takes the same names as URL query
  parameters).
- Add a panel: write a module in `src/cablebot_bringup/web/js/panels/` returning a `Panel`, and
  place it in `web/js/main.js` (vital overlays or a Debugging group).

### Full mission on the real UR5e

Nothing here has been run on the robot yet. In `config/local/bringup.yaml`, after measuring the plug and
validating the grasp orientation, set `payload_dimensions`, `payload_offset`,
`payload_geometry_configured: true` and `pickup_orientation_calibrated: true`. Replug the D435 first
(`lsusb` must show `8086:0b07`), and connect the gripper Teensy.

```bash
scripts/cablebot.sh robot-on     # if the arm is not powered and running
scripts/cablebot.sh real-run     # velocity_scale 0.1 unless you pass another value
```

`real-run` refuses if any of those is missing and waits for the robot program, counts down 5 s, then
runs the whole mission without stopping. Ctrl-C sends `/motion/stop` first; the e-stop is still your real stop. For the first runs, step
instead, so you can inspect each stage:

```bash
scripts/cablebot.sh pickup bringup_config:=$PWD/config/local/bringup.yaml \
  execute:=true scene_ready:=true velocity_scale:=0.1
scripts/cablebot.sh next     # repeat; scripts/cablebot.sh status shows the stage
```

A straight move that would leave its line or turn a joint too far is refused before moving; read the
reason and do not raise the limits to get past it.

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
`gripper_serial:=/dev/ttyACM1`. Relative `robot_calibration` and `pickup_config`
paths in the YAML resolve from the YAML's directory; command-line paths should
be absolute. An empty `pickup_config` uses the node sections in this same YAML;
a nonempty value selects a separate node-parameter file instead. Changes take
effect on the next launch. Child launches run independently keep their own
defaults; use the parent for the central configuration.

Use `/dev/serial/by-id/...`
for the Teensy where available. Quote the D435 serial string, e.g.
`d435_serial: '_123456789'`. The D435 is selected by serial, not a tty path.
The D435's default streams need a USB 3 link. Check it with `lsusb -t | grep uvcvideo`: it
should show 5000M. On a 480M (USB 2) link, for example a VM USB 2 controller, frames time out
("Frames didn't arrive within 5 seconds"). Set `d435_color_profile: '640,480,15'` and
`d435_depth_profile: '480,270,15'` until the camera is on USB 3.

The parent includes these independently runnable child launch files in
`cablebot_bringup`:

| Child launch | Starts |
| --- | --- |
| `robot_sim.launch.py` | UR5e fake driver, MoveIt, Cablebot motion endpoint and RViz |
| `d435.launch.py` | Upstream `realsense2_camera/rs_launch.py`, RGB and depth aligned to colour |
| `sim_camera.launch.py` | SIMULATION ONLY: rendered D435 for the fake robot (`sim_d435`) |
| `perception.launch.py` | D435 scene perception (`cable_pose_estimator`) |
| `gripper.launch.py` | Gripper endpoint, disabled by default |
| `mission.launch.py mock:=false` | Mission controller without synthetic observations/motion |

RViz opens by default (`launch_rviz:=true`); use `launch_rviz:=false` to disable it.
The UR driver’s separate RViz is disabled within a scoped launch group.
RViz opens the installed `cablebot_sim.rviz` automatically, showing the MoveIt robot, the
D435 colour, depth and detection images, and live markers for the box, ports and cables.
The mission consumes `/cable_pose`, `/port_box_pose` and `/port_pose` and sends moves through
the Cablebot endpoint to MoveIt.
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
`launch_robot:=false` to run the camera and mission alongside your deployment stack.

No task is submitted automatically. Execution remains disabled, scene readiness
and pickup orientation remain unasserted, and the gripper is disabled. A mission
move requests execution and will fail at the motion gate with these defaults.
For an empty-arm **plan-only** check:

```bash
scripts/cablebot.sh plan 0.40 0.10 0.35
```

`pickup_config` is an optional ROS parameter YAML for `motion_controller`,
`mission_controller`, `cable_pose_estimator` and `gripper_controller`. Explicit launch
arguments override the YAML for execution/scene gates, TCP link and mission orientation
assertion/TCP Z offset. Select `gripper_mode:=mock` explicitly for a synthetic gripper or
`gripper_mode:=serial gripper_serial:=/dev/ttyACM0` for the implemented Teensy host
interface. Firmware limitations still apply.

After checking paths and the scene, `execute:=true scene_ready:=true` permits
fake-arm execution. This does not supply camera extrinsics, calibrated pickup
orientation or payload geometry. The full mission cycle still requires the
calibrations and held-object configuration described below, plus a suitable
robot/gripper model. No identity camera transform or synthetic observation is
created. Without the `camera_link` mount in the robot model, perception publishes nothing.

Use `scripts/cablebot.sh status` and `next` in another sourced terminal for manual
stepping. A failure requires reset. Disable groups with `launch_robot:=false`,
`launch_d435:=false`, `launch_perception:=false`,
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
scripts/cablebot.sh next  #  1: home
scripts/cablebot.sh next  #  2: scan: locate cable and port box
scripts/cablebot.sh next  #  3: move above the cable, gripper turned to the plug
scripts/cablebot.sh next  #  4: close-up: refine the grasp
scripts/cablebot.sh next  #  5: open gripper
scripts/cablebot.sh next  #  6: plan to pregrasp, then straight descent
scripts/cablebot.sh next  #  7: close, confirm object contact, attach collision proxy
scripts/cablebot.sh next  #  8: straight lift, back above the cable
scripts/cablebot.sh next  #  9: above the port box, gripper still pointing down
scripts/cablebot.sh next  # 10: close-up: locate the port for this plug type
scripts/cablebot.sh next  # 11: turn the gripper, straight above the port
scripts/cablebot.sh next  # 12: straight down to just above the port
scripts/cablebot.sh next  # 13: slow 10 mm insertion
scripts/cablebot.sh next  # 14: release
scripts/cablebot.sh next  # 15: straight up
scripts/cablebot.sh next  # 16: home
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
ros2 service call /mission/reset std_srvs/srv/Trigger '{}'       # full: closed ports forgotten
ros2 service call /mission/next_cable std_srvs/srv/Trigger '{}'  # after a finished cable: scan for the next
ros2 service call /mission/continue std_srvs/srv/Trigger '{}'    # after a failure/stop: next cable from home
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
ros2 action send_goal /execute_task cablebot_interfaces/action/ExecuteTask \
  '{cable_ids: [], port_ids: []}' --feedback
```

The current action accepts empty ID arrays only: it takes the cable nearest the robot, not ID-based selection.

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

Perception works in `base_link`, using the camera pose from TF at each image's time. It finds:

* **Port box:** from depth, a raised flat block of the configured size and top height, in any orientation.
* **Cables:** from colour (dark, HSV V at or below `black_max_value`), projected onto the table. A blue label means `usb_a` and a yellow label means `rj45`; unlabelled cables use `default_connector_type`. The plug end is the labelled end, otherwise the wider end.
* **Ports:** dark or recessed rectangles on the box top, classified by size. They need the close-up view from above the box.

Check `/depth/debug_image`, which shows what was detected and marks it. These are geometric heuristics: dark marks on the table, curled or touching cables, or a box and ports that look different from the assumptions can defeat them, so tune them on the real bench.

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

Without the camera mount in the robot model, perception logs a missing TF and publishes nothing. Do not invent a transform to make it run: measure it (`docs/MOTION_PLANNING.md` section 3).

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

Stop all mock nodes first; never run duplicate servers for the same motion or gripper endpoints. Start the independently tested RealSense/depth, gripper, UR/MoveIt and motion components from the sections above. Confirm the calibrated TF and planning scene, then start the mission only:

```bash
scripts/cablebot.sh mission \
  pickup_orientation_calibrated:=true tcp_z_offset:=0.0
```

`tcp_z_offset` is the measured **base Z** offset from the detected housing gripping point to the commanded TCP at grasp. The example zero is not a calibration. Staging, pregrasp and grasp all require a reachable fixed tool orientation. Additional mission parameters can be set by running the node directly:

```bash
source scripts/env.sh
ros2 run cablebot_mission mission_controller --ros-args \
  -p pickup_orientation_calibrated:=true \
  -p tcp_z_offset:=0.02 \
  -p open_width:=0.04 -p closed_width:=0.0
```

Run `scripts/cablebot.sh next` once per stage. Inspect each pose and outcome. The close stage requires successful action completion with measured object contact (`stalled=true` under this project's protocol) and a successful collision-scene attachment. On any failure the mission requests stop and needs an explicit reset. Once the sequence is repeatable, use `scripts/cablebot.sh run` for the remaining stages.

The mission freezes the accepted box, port and grasp poses for the current trial. Keep the table, cable and fixture stationary between manually stepped stages; reset/re-observe if they move. Current transfer monitoring checks command results and initial grip evidence; continuous grip-loss/tension monitoring is a later addition.

## 8. Independent testing terminals

From the repository root, run these commands in separate terminals:

```bash
scripts/cablebot.sh mock    # terminal 1: synthetic backend and mission
scripts/cablebot.sh status  # terminal 2: observe mission state
scripts/cablebot.sh next    # terminal 3: manually request one stage
```

Repeat `next` only after inspecting each stage result. Use `stop` and `reset`
through the same CLI as described above.

To test perception on its own, run `scripts/cablebot.sh realsense` and
`scripts/cablebot.sh depth` in separate terminals, with the robot model publishing TF. These
do not start robot motion or submit a mission goal.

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

## 10. Camera/perception data collection with rosbag

The capture target is the D435 colour and aligned depth with intrinsics, detections, mission
status and TF. No full pickup is required. Stop other camera acquisition processes.

Terminal 1 (repository root):

```bash
source scripts/env.sh
scripts/cablebot.sh capture
# Optional local central configuration:
# scripts/cablebot.sh capture bringup_config:="$PWD/config/local/bringup.yaml"
```

This uses the existing D435/perception/mission stack and configured UR5e/RViz.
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
ros2 topic hz /camera/camera/color/image_raw
# Ctrl-C, then:
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
# Ctrl-C, then:
ros2 topic echo /cable_pose --once
```

`/cable_pose`, `/port_box_pose` and `/port_pose` are in `base_link` (metres). No detection
means no message. RViz shows the colour, depth and annotated images.

Terminal 3 (or reuse terminal 2):

```bash
scripts/cablebot.sh record
# Or choose a new output directory (must not already exist):
# scripts/cablebot.sh record "$PWD/recordings/labelled_connector_trial_01"
```

To record only around the port check, run `scripts/cablebot.sh record-ports` beside the
mission (`real-run`, `sim-run`, ...). It watches `/task_status`, starts the same recorder
when the arm sets off for the port box (next stage `move_fixture`) and finalises the bag when
the port check is over, one bag `recordings/port_check_<time>` per mission cycle, until Ctrl-C.
At 640x480 and 30 Hz the raw images take roughly 55 MB/s (estimate), so check free disk first.

Before creating a bag, the recorder waits up to 15 seconds for nonempty images
on `/camera/camera/color/image_raw` and
`/camera/camera/aligned_depth_to_color/image_raw`. It cancels if any stream is
missing; keep camera bringup running in a separate terminal with the same
`ROS_DOMAIN_ID`. Recording does not start acquisition. Camera subscriptions use
best-effort, volatile QoS to accept sensor-data publishers.

The recorder selects camera RGB/depth/camera-info, the debug image, cable, box and port
detections, markers, mission status, gripper state/electrical telemetry (if a gripper is running), TF and ROS logs. Missing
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

Check nonzero message counts for the D435 colour, aligned depth, colour
camera info and task status. Check `/cable_pose` when a valid labelled connector
was present.
Record trial notes separately: marker colour/type, known ruler distance, camera
placement, lighting and calibration filenames. Rosbag stores ROS topic messages,
not RViz screenshots, parameter files or `/mission/next` service request/results.
`/task_status` stores the current stage/failure flags, not numeric move targets.
Copy the central YAML/calibration files alongside the bag for reproducibility.

The mission stays at its current stage until stepped; a stage that requests motion is rejected
in capture mode. Do not run the full mission to collect stationary perception data.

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
