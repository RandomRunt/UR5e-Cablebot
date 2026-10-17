#!/usr/bin/env bash
# Source in a terminal, or use cablebot.sh (which sources it automatically).
CABLEBOT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
if [[ ! -f "$CABLEBOT_ROOT/install/setup.bash" ]]; then
  echo 'Build first: PYTHONNOUSERSITE=1 colcon build --symlink-install' >&2
  return 1
fi
source "$CABLEBOT_ROOT/install/setup.bash"
