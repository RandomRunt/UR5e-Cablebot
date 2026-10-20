#!/usr/bin/env bash
set -e
source "$(dirname -- "$0")/env.sh"
cd "$CABLEBOT_ROOT"
command_name="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
case "$command_name" in
  capture) exec ros2 launch cablebot_bringup capture.launch.py "$@" ;;
  record) exec "$CABLEBOT_ROOT/scripts/record_session.sh" "$@" ;;
  pickup) exec ros2 launch cablebot_bringup pickup.launch.py "$@" ;;
  mock) exec ros2 launch cablebot_bringup mock_mission.launch.py "$@" ;;
  mission) exec ros2 launch cablebot_bringup mission.launch.py mock:=false "$@" ;;
  next|reset|stop) exec ros2 service call "/mission/$command_name" std_srvs/srv/Trigger '{}' ;;
  run) exec ros2 action send_goal /execute_task cablebot_interfaces/action/ExecuteTask '{cable_ids: [], port_ids: []}' --feedback ;;
  status) exec ros2 topic echo /task_status ;;
  gripper-mock) exec ros2 run gripper_control_pkg gripper_controller --ros-args -p mode:=mock "$@" ;;
  gripper-serial) exec ros2 run gripper_control_pkg gripper_controller --ros-args -p mode:=serial "$@" ;;
  grip)
    width="${1:?Usage: cablebot.sh grip WIDTH_METRES [EFFORT]}"
    effort="${2:-10.0}"
    [[ "$width" =~ ^[0-9]+([.][0-9]+)?$ && "$effort" =~ ^[0-9]+([.][0-9]+)?$ ]] || exit 2
    exec ros2 action send_goal /gripper_command control_msgs/action/GripperCommand "{command: {position: $width, max_effort: $effort}}" --feedback ;;
  webcam) exec ros2 run webcam_pkg webcam --ros-args "$@" ;;
  workspace) exec ros2 run port_perception_pkg port_locator --ros-args "$@" ;;
  depth) exec ros2 run cable_perception_pkg cable_pose_estimator --ros-args "$@" ;;
  realsense) exec ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true "$@" ;;
  motion) exec ros2 launch cablebot_bringup motion.launch.py "$@" ;;
  plan|move|linear)
    [[ $# -eq 3 ]] || { echo 'Usage: cablebot.sh plan|move|linear X Y Z (metres, base_link; tool points down)' >&2; exit 2; }
    for arg in "$@"; do [[ "$arg" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || exit 2; done
    execute=false; cartesian=false
    [[ "$command_name" == plan ]] || execute=true
    [[ "$command_name" != linear ]] || cartesian=true
    exec ros2 service call /motion/move cablebot_interfaces/srv/MoveToPose "{target: {header: {frame_id: base_link}, pose: {position: {x: $1, y: $2, z: $3}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}, execute: $execute, cartesian: $cartesian}" ;;
  motion-rearm) exec ros2 service call /motion/rearm std_srvs/srv/Trigger '{}' ;;
  motion-stop) exec ros2 service call /motion/stop std_srvs/srv/Trigger '{}' ;;
  *) cat <<'HELP'
Usage: scripts/cablebot.sh COMMAND [args]
  capture [launch arguments]                    # camera session, execution disabled
  record [OUTPUT_DIRECTORY] [rosbag options]     # Ctrl-C finalises the bag
  pickup [launch arguments]                     # UR5e (fake default) + cameras + mission
  mock | mission | next | run | reset | stop | status
  webcam | workspace | realsense | depth           # ROS arguments forwarded
  gripper-mock | gripper-serial | grip WIDTH [EFFORT]
  motion urdf:=... srdf:=... kinematics:=...       # plan-only by default
  plan X Y Z | move X Y Z | linear X Y Z | motion-stop
See docs/PICKUP_TESTING.md for setup, stage order and hardware prerequisites.
HELP
  ;;
esac
