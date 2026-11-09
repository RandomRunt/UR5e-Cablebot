# Cablebot Perception — Terminal Commands

## Setup

Project directory:
```bash
cd ~/MTRN4321_GroupProject/MTRN4231-A-3-Cablebot
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Run these setup commands in each new terminal unless otherwise specified.

## Terminal 1 — ROS Bag Playback


### if testing video
Start this AFTER the perception node is running.

```bash
ros2 bag play recordings/trial_01 --topics \
/camera/camera/color/image_raw \
/camera/camera/aligned_depth_to_color/image_raw \
/camera/camera/color/camera_info
```

Replace `recordings/trial_01` with the recording you want to test.

To replay continuously, add `--loop`.


### if testing irl
```bash
ros2 launch realsense2_camera rs_launch.py \
enable_color:=true \
enable_depth:=true \
align_depth.enable:=true
```


## Terminal 2 — Perception Node

```bash
ros2 run cablebot_perception cable_pose_estimator \
--ros-args -p enable_port_detection:=true
```

YOLO currently uses CPU inference by default.

## Terminal 3 — Camera Visualisation

Use a normal **Ubuntu terminal** rather than the VS Code terminal.

```bash
ros2 run rqt_image_view rqt_image_view
```

Select:

```text
/depth/debug_image
```

Other useful topic:

```text
/camera/camera/color/image_raw
```

## Terminal 4 — Cable Pose

```bash
ros2 topic echo /cable_pose
```

## Terminal 5 — Port Pose

```bash
ros2 topic echo /port_pose
```

## Terminal 6 — Perception FPS

```bash
ros2 topic hz /depth/debug_image --window 30
```

## Terminal 7 — Camera FPS

```bash
ros2 topic hz /camera/camera/color/image_raw --window 30
```

## Rebuild Perception Package

Run after modifying the perception source code.

```bash
cd ~/MTRN4321_GroupProject/MTRN4231-A-3-Cablebot
source /opt/ros/humble/setup.bash

PYTHONNOUSERSITE=1 colcon build --symlink-install \
--packages-up-to cablebot_perception

source install/setup.bash
```

Restart the perception node after rebuilding.

## Test CPU-Only Inference

If automatic CUDA selection is enabled in the code:

```bash
CUDA_VISIBLE_DEVICES=-1 ros2 run cablebot_perception cable_pose_estimator \
--ros-args -p enable_port_detection:=true
```

The current YOLO code already specifies `device="cpu"`.


## YOLO Model Files

Current model used by perception:

```text
src/cablebot_perception/cablebot_perception/models/cablebot_yolo.pt
```

Training data:

```text
dataset/
```

Training runs and recordings are excluded from GitHub.


## Recommended Startup Order

1. Terminal 2 — Perception node
2. Terminal 3 — RQT image viewer
3. Terminal 4 — Cable pose
4. Terminal 5 — Port pose
5. Terminal 6 — Perception FPS (optional)
6. Terminal 7 — Camera FPS (optional)
7. Terminal 1 — ROS bag playback