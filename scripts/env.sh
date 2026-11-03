#!/usr/bin/env bash
# Source in a terminal, or use cablebot.sh (which sources it automatically).
CABLEBOT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONNOUSERSITE=1
if ! (
  source /etc/os-release
  [[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]]
); then
  echo 'Cablebot requires Ubuntu 22.04 LTS and ROS 2 Humble.' >&2
  return 1
fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
  echo 'Open a clean terminal with ROS 2 Humble; another ROS distro is already sourced.' >&2
  return 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo 'Install ROS 2 Humble in /opt/ros/humble first.' >&2
  return 1
fi
source /opt/ros/humble/setup.bash || return 1
if [[ ! -f "$CABLEBOT_ROOT/install/setup.bash" ]]; then
  echo 'Build first: PYTHONNOUSERSITE=1 colcon build --symlink-install' >&2
  return 1
fi
source "$CABLEBOT_ROOT/install/setup.bash" || return 1
if [[ "${ROS_DISTRO:-}" != humble ]]; then
  echo 'Workspace underlays must use Humble. Rebuild in a clean Humble terminal.' >&2
  return 1
fi
