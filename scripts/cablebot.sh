#!/usr/bin/env bash
set -e
source "$(dirname -- "$0")/env.sh"
cd "$CABLEBOT_ROOT"
command_name="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
case "$command_name" in
  sim)
    # Explicit CLI defaults override any machine-local real-hardware settings.
    # Allow headless/scene/tool/execution options, but never physical subsystems.
    for arg in "$@"; do
      case "$arg" in
        robot_mode:=fake|launch_robot:=true|launch_d435:=false|launch_perception:=false|launch_gripper:=false|launch_mission:=false) ;;
        robot_mode:=*|launch_robot:=*|launch_d435:=*|launch_perception:=*|launch_gripper:=*|launch_mission:=*)
          echo 'sim requires fake hardware and disables the camera, perception, mission and gripper; use pickup for other setups.' >&2
          exit 2 ;;
      esac
    done
    exec ros2 launch cablebot_bringup pickup.launch.py \
      robot_mode:=fake launch_robot:=true launch_rviz:=true \
      launch_d435:=false launch_sim_camera:=false launch_perception:=false \
      launch_gripper:=false launch_mission:=false \
      simulation_scene:=true end_effector_stub:=false end_effector:=gripper workcell:=true \
      tcp_link:=auto execute:=false scene_ready:=false "$@" ;;
  sim-mission)
    # Full camera-driven mission on the FAKE robot with a rendered D435 (no devices).
    exec ros2 launch cablebot_bringup pickup.launch.py \
      robot_mode:=fake launch_robot:=true launch_rviz:=true \
      launch_d435:=false launch_sim_camera:=true launch_perception:=true \
      launch_gripper:=true gripper_mode:=mock launch_mission:=true \
      simulation_scene:=true end_effector_stub:=false end_effector:=gripper workcell:=true \
      tcp_link:=auto execute:=true scene_ready:=true pickup_orientation_calibrated:=true \
      velocity_scale:=0.5 "$@" ;;
  sim-run) exec "$CABLEBOT_ROOT/scripts/run_mission.sh" sim "$@" ;;
  real-run) exec "$CABLEBOT_ROOT/scripts/run_mission.sh" real "$@" ;;
  capture) exec ros2 launch cablebot_bringup capture.launch.py "$@" ;;
  record) exec "$CABLEBOT_ROOT/scripts/record_session.sh" "$@" ;;
  record-ports) exec /usr/bin/python3 "$CABLEBOT_ROOT/scripts/record_port_check.py" "$@" ;;
  pickup) exec ros2 launch cablebot_bringup pickup.launch.py "$@" ;;
  web) export CABLEBOT_ROOT; exec ros2 launch cablebot_bringup web.launch.py "$@" ;;
  web-real) export CABLEBOT_ROOT; exec "$CABLEBOT_ROOT/scripts/web_real.sh" "$@" ;;
  mock) exec ros2 launch cablebot_bringup mock_mission.launch.py "$@" ;;
  mission) exec ros2 launch cablebot_bringup mission.launch.py mock:=false "$@" ;;
  next|reset|stop) exec ros2 service call "/mission/$command_name" std_srvs/srv/Trigger '{}' ;;
  run) exec ros2 action send_goal /execute_task cablebot_interfaces/action/ExecuteTask '{cable_ids: [], port_ids: []}' --feedback ;;
  status) exec ros2 topic echo /task_status ;;
  gripper-mock) exec ros2 run cablebot_gripper gripper_controller --ros-args -p mode:=mock "$@" ;;
  gripper-serial) exec ros2 run cablebot_gripper gripper_controller --ros-args -p mode:=serial "$@" ;;
  gripper-open|gripper-close|gripper-home)
    gripper_command="${command_name#gripper-}"
    exec ros2 service call /gripper/control cablebot_interfaces/srv/GripperControl "{command: ${gripper_command^^}}" ;;
  gripper-stop|gripper-rearm)
    exec ros2 service call "/gripper/${command_name#gripper-}" std_srvs/srv/Trigger '{}' ;;
  gripper-telemetry) exec ros2 topic echo /gripper/telemetry ;;
  grip)
    width="${1:?Usage: cablebot.sh grip WIDTH_METRES [EFFORT]}"
    effort="${2:-10.0}"
    [[ "$width" =~ ^[0-9]+([.][0-9]+)?$ && "$effort" =~ ^[0-9]+([.][0-9]+)?$ ]] || exit 2
    exec ros2 action send_goal /gripper_command control_msgs/action/GripperCommand "{command: {position: $width, max_effort: $effort}}" --feedback ;;
  depth) exec ros2 run cablebot_perception cable_pose_estimator --ros-args "$@" ;;
  realsense) exec ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true "$@" ;;
  motion) exec ros2 launch cablebot_bringup motion.launch.py "$@" ;;
  plan|move|linear)
    [[ $# -eq 3 ]] || { echo 'Usage: cablebot.sh plan|move|linear X Y Z (metres, base_link; gripper keeps its current orientation)' >&2; exit 2; }
    for arg in "$@"; do [[ "$arg" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || exit 2; done
    execute=false; cartesian=false
    [[ "$command_name" == plan ]] || execute=true
    [[ "$command_name" != linear ]] || cartesian=true
    exec ros2 service call /motion/move cablebot_interfaces/srv/MoveToPose "{target: {header: {frame_id: base_link}, pose: {position: {x: $1, y: $2, z: $3}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 0.0}}}, execute: $execute, cartesian: $cartesian}" ;;
  home|home-move)
    execute=false; [[ "$command_name" == home ]] || execute=true
    exec ros2 service call /motion/named cablebot_interfaces/srv/MoveToNamed "{name: home, execute: $execute}" ;;
  demo) exec ros2 run cablebot_mission representative_path --ros-args "$@" ;;
  motion-rearm) exec ros2 service call /motion/rearm std_srvs/srv/Trigger '{}' ;;
  # Real UR5e from the terminal (pendant in Remote Control; launch with headless_mode).
  robot-on)
    ros2 service call /dashboard_client/close_safety_popup std_srvs/srv/Trigger '{}' >/dev/null
    ros2 service call /dashboard_client/power_on std_srvs/srv/Trigger '{}'
    sleep 3
    exec ros2 service call /dashboard_client/brake_release std_srvs/srv/Trigger '{}' ;;
  robot-off) exec ros2 service call /dashboard_client/power_off std_srvs/srv/Trigger '{}' ;;
  robot-program) exec ros2 service call /io_and_status_controller/resend_robot_program std_srvs/srv/Trigger '{}' ;;
  robot-unlock)
    ros2 service call /dashboard_client/close_safety_popup std_srvs/srv/Trigger '{}' >/dev/null
    ros2 service call /dashboard_client/unlock_protective_stop std_srvs/srv/Trigger '{}'
    sleep 1
    exec ros2 service call /io_and_status_controller/resend_robot_program std_srvs/srv/Trigger '{}' ;;
  robot-status)
    ros2 service call /dashboard_client/is_in_remote_control ur_dashboard_msgs/srv/IsInRemoteControl '{}' | grep -E "remote_control|answer"
    ros2 service call /dashboard_client/get_robot_mode ur_dashboard_msgs/srv/GetRobotMode '{}' | grep -E "answer"
    ros2 service call /dashboard_client/get_safety_mode ur_dashboard_msgs/srv/GetSafetyMode '{}' | grep -E "answer"
    exec ros2 service call /dashboard_client/program_running ur_dashboard_msgs/srv/IsProgramRunning '{}' | grep -E "program_running|answer" ;;
  motion-stop) exec ros2 service call /motion/stop std_srvs/srv/Trigger '{}' ;;
  *) cat <<'HELP'
Usage: scripts/cablebot.sh COMMAND [args]
  capture [launch arguments]                    # D435 session, execution disabled
  record [OUTPUT_DIRECTORY] [rosbag options]     # Ctrl-C finalises the bag
  record-ports                                  # one short bag per mission, only around the port check (run beside real-run)
  pickup [launch arguments]                     # UR5e (fake default) + D435 + mission
  web-real [bringup_config:=...] [velocity_scale:=0.2] # one command: dashboard + REAL session (checks, opens the page; powers on only if the robot program is not running, as real-run)
  web [rviz_view:=false] [port:=8000]           # browser dashboard at http://localhost:8000 (start first;
                                                # then e.g. DISPLAY=:99 scripts/cablebot.sh sim-mission for RViz in it)
  sim-run [--exit] [sim_scene:=...] [sim_cable_type:=rj45] # one command: starts the simulation and runs the whole mission
  real-run [--exit] [velocity_scale:=0.2] # one command, REAL UR5e: checks devices, powers on, 5 s countdown, whole mission
  sim-mission [sim_scene:=cx,cy,cyaw,bx,by,byaw] # full mission, fake UR5e, rendered D435; no devices
  sim [launch arguments]                        # fake UR5e + gripper + table/PC + RViz; no devices
    execute:=true scene_ready:=true              # enable FAKE execution
    velocity_scale:=0.5                          # faster fake motion
    end_effector:=none|stub workcell:=false      # empty arm / orange stub; no PC
    simulation_scene:=false                      # upstream empty-arm scene/startup
  mock | mission | next | run | reset | stop | status
  realsense | depth                               # ROS arguments forwarded
  gripper-mock | gripper-serial | grip WIDTH [EFFORT]
  gripper-open | gripper-close | gripper-home      # high-level Teensy commands
  gripper-stop | gripper-rearm | gripper-telemetry
  motion urdf:=... srdf:=... kinematics:=...       # plan-only by default
  plan X Y Z | move X Y Z | linear X Y Z | motion-stop
  home | home-move                                # plan / execute the named home target
  robot-status | robot-on | robot-off              # real UR5e via the dashboard (Remote Control)
  robot-program | robot-unlock                    # (re)send the driver program / clear protective stop
  demo [-p execute:=true] [-p confirm:=true]      # Home->Approach->Pick->Move-to-PC->Align
See docs/PICKUP_TESTING.md for setup, stage order and hardware prerequisites.
HELP
  ;;
esac
