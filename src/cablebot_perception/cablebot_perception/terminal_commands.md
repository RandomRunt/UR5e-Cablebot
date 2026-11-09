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

Start this AFTER the perception node is running.

```bash
ros2 bag play recordings/trial_01 --topics \
  /camera/camera/color/image_raw \
  /camera/camera/aligned_depth_to_color/image_raw \
  /camera/camera/color/camera_info
```

Replace `recordings/trial_01` with the recording you want to test.

To replay continuously, add `--loop`.

## Terminal 2 — Perception Node

```bash
ros2 run cablebot_perception cable_pose_estimator \
  --ros-args -p enable_port_detection:=true
```

YOLO currently uses CPU inference by default.

## Terminal 3 — Camera Visualisation

Use a normal Ubuntu terminal rather than the VS Code terminal.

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

## GitHub

Current development branch:

```text
vision/yolo
```

Check status:

```bash
git status
```

Switch to vision branch:

```bash
git switch vision/yolo
```

Stage specific files:

```bash
git add <file_path>
```

Commit changes:

```bash
git commit -m "Commit message"
```

Push changes:

```bash
git push origin vision/yolo
```

## YOLO Model Files

Current model used by perception:

```text
src/cablebot_perception/cablebot_perception/models/cablebot_yolo.pt
```

New rotation-trained model (not yet integrated):

```text
runs/detect/runs/detect/rotation_experiment/weights/best.pt
```

Training data:

```text
dataset/
```

Training runs and recordings are excluded from GitHub.

## Pending Work

- Test upside-down cable and connector orientations.
- Test USB-A and RJ45 connectors and ports at different angles.
- Evaluate the new rotation-trained model against the original model.
- Test the two new ROS bag recordings.
- Replace the existing YOLO weights only after successful testing.
- Push updated model weights to GitHub.

## Recommended Startup Order

1. Terminal 2 — Perception node
2. Terminal 3 — RQT image viewer
3. Terminal 4 — Cable pose
4. Terminal 5 — Port pose
5. Terminal 6 — Perception FPS (optional)
6. Terminal 7 — Camera FPS (optional)
7. Terminal 1 — ROS bag playback