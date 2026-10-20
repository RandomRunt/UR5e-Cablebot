#!/usr/bin/env bash
# Simulated UR5e (fake hardware) + MoveIt RViz + webcam + D435.
# Based on 4231_scripts/setupFakeur5e.sh. Run from the repository root after
# `colcon build`. Set WEBCAM_DEV if the webcam is not /dev/video0.
#
# In the MoveIt RViz window, add two Image displays once:
#   /webcam/image_raw   and   /camera/camera/color/image_raw
# then File > Save Config As > src/cablebot_bringup/config/cablebot_sim.rviz
# On later runs: File > Open Config (or Recent Configs) and pick that file.

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
WEBCAM_DEV="${WEBCAM_DEV:-/dev/video0}"
# install/setup.bash chains the same underlays (ROS, course UR driver/MoveIt) used at build time.
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "Build first: cd $ROOT && PYTHONNOUSERSITE=1 colcon build --symlink-install" >&2; exit 1
fi
SRC="source $ROOT/install/setup.bash; export PYTHONNOUSERSITE=1"

# Humble uses use_fake_hardware; Jazzy and later (e.g. Lyrical) use use_mock_hardware.
DISTRO="$(bash -c "$SRC; echo \$ROS_DISTRO")"
# Lyrical also checks the robot model against a real robot at start-up; skip that in simulation.
if [[ "$DISTRO" == "humble" ]]; then MOCK_ARG="use_fake_hardware:=true"; else MOCK_ARG="use_mock_hardware:=true verify_robot_model:=false"; fi
echo "ROS distro: $DISTRO  ->  $MOCK_ARG"

# 1. UR driver with simulated (fake/mock) hardware, as in setupFakeur5e.sh
gnome-terminal -t "DriverServer" -- bash -c "$SRC; ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e robot_ip:=yyy.yyy.yyy.yyy initial_joint_controller:=joint_trajectory_controller \
  $MOCK_ARG launch_rviz:=false; exec bash"
sleep 5

# 2. MoveIt server + RViz (robot, planning, trajectory)
gnome-terminal -t "MoveitServer" -- bash -c "$SRC; ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur5e launch_rviz:=true; exec bash"
sleep 3

# 3. Cameras
gnome-terminal -t "Webcam" -- bash -c "$SRC; ros2 run webcam_pkg webcam --ros-args -p device:=$WEBCAM_DEV; exec bash"
gnome-terminal -t "D435" -- bash -c "$SRC; ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true; exec bash"
