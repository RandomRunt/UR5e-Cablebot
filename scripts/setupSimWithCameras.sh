#!/usr/bin/env bash
# UR5e fake hardware + mission + MoveIt/RViz + real V4L2 webcam and D435.
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/env.sh"
if [[ -n "${WEBCAM_DEV:-}" ]]; then
  set -- "webcam_device:=$WEBCAM_DEV" "$@"
fi
exec ros2 launch cablebot_bringup pickup.launch.py "$@"
