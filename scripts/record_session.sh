#!/usr/bin/env bash
# Real camera/perception capture. Start acquisition separately; Ctrl-C finalises.
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/env.sh"
output="${1:-$CABLEBOT_ROOT/recordings/session_$(date +%Y%m%d_%H%M%S)}"
if [[ $# -gt 0 ]]; then shift; fi
if [[ -e "$output" ]]; then
  echo "Output already exists; choose a new bag directory: $output" >&2
  exit 2
fi
/usr/bin/python3 "$script_dir/check_camera_streams.py" || exit $?
mkdir -p -- "$(dirname -- "$output")"
echo "Recording to $output; Ctrl-C stops and finalises the bag."
echo 'Missing topics are not fabricated; check ros2 bag info after recording.'
exec ros2 bag record --storage sqlite3 --output "$output" \
  --qos-profile-overrides-path "$CABLEBOT_ROOT/src/cablebot_bringup/config/recording_qos.yaml" \
  "$@" \
  /webcam/image_raw /webcam/camera_info /webcam/debug_image /webcam/detections \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw \
  /camera/camera/aligned_depth_to_color/camera_info \
  /depth/debug_image /workspace_waypoints /cable_pose /task_status \
  /gripper_state /gripper/telemetry \
  /tf /tf_static /rosout
