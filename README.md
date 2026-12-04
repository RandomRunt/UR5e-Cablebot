# MTRN4231 Group A-3. Cablebot: Autonomous cable pickup and port insertion with a UR5e

Cablebot is a UR5e that finds loose USB-A and Ethernet cables on a table, picks each one up by its cable head and plugs it into a matching free port, guided by a wrist-mounted depth camera and force feedback.

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [System Architecture](#2-system-architecture)
3. [Technical Components](#3-technical-components)
4. [Installation and Setup](#4-installation-and-setup)
5. [Running the System](#5-running-the-system)
6. [Results and Demonstration](#6-results-and-demonstration)
7. [Discussion and Future Work](#7-discussion-and-future-work)
8. [Contributors and Roles](#8-contributors-and-roles)
9. [Repository Structure](#9-repository-structure)
10. [References and Acknowledgements](#10-references-and-acknowledgements)

## 1. Project Overview

### Problem statement

Technicians in cable-intensive environments routinely perform repetitive yet sensitive connection tasks across varied connector types, resulting in a manual process vulnerable to errors and inefficiencies.

### Customer profile

The intended customer is a data-centre technician or integrator who needs loose USB-A and Ethernet cables connected to a device or port panel without custom fixtures, and who can supervise from a real-time dashboard instead of plugging each cable by hand.

### Robot functionality

- Runs automatically, or semi-automatically with the operator choosing a cable and port on the dashboard.
- Detects each cable and port, with its type (USB-A or RJ45) and position, from an overhead scan.
- Refines the detection of the chosen cable and port with close-up scans.
- Grips the cable using wrist force to find the table and a Force Sensing Resistor (FSR) in the jaw to confirm the grip.
- Inserts the cable head with force feedback, searching around the port after a miss.
- Releases the cable, remembers the port as filled, and can repeat until no cable or free port is left.
- Starts with a single command and shows live progress on a browser dashboard.

### Demonstration video

**High Resolution Youtube Link**: https://youtu.be/498u67IUSSM

https://github.com/user-attachments/assets/aebc9a69-7e5b-49d3-97aa-2aa5bf93d782

*Figure 1. Cablebot inserting a USB-A and an RJ45 cable into their respective ports.*

## 2. System Architecture

The system is split into seven ROS 2 Humble packages. Figure 2 shows each package with its nodes, and the topics, services and actions between them, so it serves as both the package-level and the node-level diagram.

![System architecture](README%20Images/Architecture.png)
*Figure 2. Packages, nodes, topics, services and actions.*

Figure 2 was drawn by hand from the source code, so Figure 3 is included as a check on it. It is the graph that `rqt_graph` generated from the running system (here a simulation session, so the camera node is `sim_d435`), and it shows the same nodes exchanging the same topics. `rqt_graph` only shows topics and the feedback and status topics of actions, not services, so the `/motion/*`, `/mission/*` and `/gripper/*` service calls in Figure 2 do not appear in it. It also includes the UR driver's controllers and MoveIt's internal topics, which Figure 2 leaves out for readability.

![rqt_graph of the running system](README%20Images/rqt_clean.svg)
*Figure 3. `rqt_graph` of the running system, showing the live nodes and topics.*

### 2.1 Node descriptions

| Node | Package | Function |
| --- | --- | --- |
| `yolo_detector` | `cablebot_perception` | Finds cable heads and ports in the D435 colour image with the trained YOLO model |
| `cable_pose_estimator` | `cablebot_perception` | Finds the port boxes and cables from depth, combines them with the YOLO detections, and publishes their positions in the robot's base frame on `/cable_pose`, `/port_box_pose` and `/port_pose` |
| `mission_controller` | `cablebot_mission` | Runs the mission stages, chooses the cable, port and box, and responds to the force and grip readings |
| `motion_controller` | `cablebot_motion` | Plans and runs every arm move with MoveIt 2, checking it against the collision scene |
| `gripper_controller` | `cablebot_gripper` | Sends commands to the Teensy and closes the gripper until the FSR confirms a grip |
| `launch_manager` | `cablebot_bringup` | Starts and stops a simulation or real-robot session from the dashboard, and checks the hardware before a real run |
| `pose_markers`, `gripper_visual`, `tcp_pose` | `cablebot_bringup` | Show the detections, the moving gripper fingers and the gripper position in RViz and on the dashboard |
| `simulation_scene` | `cablebot_bringup` | Adds the table, safety planes and port box to the collision scene |
| `sim_d435`, `mock_backend` | `cablebot_bringup` | Simulation only. A rendered camera with simulated wrist force, and a stand-alone backend for testing the mission |

The system also runs nodes from existing packages that we did not write. These are `realsense2_camera` (camera driver), `ur_robot_driver` (UR5e driver), `move_group` (MoveIt 2), `robot_state_publisher`, and `rosbridge_websocket` and `web_video_server` (the dashboard's link to ROS).

### 2.2 Custom interfaces

| Interface | Type | Purpose |
| --- | --- | --- |
| `ConnectorDetection` | msg | One detected cable head, with its type, position, grasp pose, direction and confidence |
| `PortDetection` | msg | One detected port, with its type, position and confidence |
| `BoxDetection` | msg | One detected port box, with the position of its top face, its size and confidence |
| `GripperTelemetry` | msg | The FSR reading, servo command and fault flags sent back by the Teensy |
| `GripperState` | msg | Jaw width and grip flags, used by the simulated gripper |
| `MoveToPose` | srv | Moves the gripper to a pose, freely or in a straight line, or only plans the move |
| `MoveToNamed` | srv | Moves the arm to a saved joint position such as Home |
| `GripperControl` | srv | Opens, closes or homes the gripper, and reports whether the FSR felt contact |
| `SelectTarget` | srv | Sends the operator's cable and port choice from the dashboard map |
| `StartSession` | srv | Starts a simulation or real-robot session from the dashboard |
| `ExecuteTask` | action | Runs the mission and reports the current stage as it goes |
| `ManipulateCable`, `VerifyConnection` | action, srv | Reserved for future use and not yet implemented |

### 2.3 Closed-loop state machine

The intended functionality flowchart is described by the closed-loop state machine in Figure 4, which details the main tasks throughout the process, as well as the individual states of each task. This is depicted as a Harel state machine diagram, where the state machine is driven by sensor readings, real-time feedback, and any commands given in manual operation.

![Mission state machine](README%20Images/mission_statechart.drawio%281%29.svg)
*Figure 4. Closed-loop mission state machine.*

The mission's 17 stages are grouped into four tasks in Figure 4, with some related stages combined into one state. Each arrow shows the sensor or motion planner result that ends a state. **Insert one cable** runs one cycle, and **Insert all cables** repeats until no cable or free port is left. **Reset all** reopens every port, for when the workspace has been reset by hand. The table below shows how the mission handles failures.

| Situation | Mission response |
| --- | --- |
| A stage cannot finish (no detection, no table contact, dropped cable head, failed move) | The stage is retried up to 3 times |
| The approach to a port is blocked | Returns home and rescans the box, at most twice |
| Retries run out, the cable head is not seated after the search, or Stop is pressed | The mission stops and shows the reason on the dashboard |
| Continue is pressed after a stop | Starts again from home with the next cable, so any cable left in the gripper should be removed by hand first |

If the UR5e's control program has dropped out, it is restarted automatically before the retry. However, if the robot has made a safety stop, such as after a collision, the mission stops instead so that an operator can check it.

## 3. Technical Components

### 3.1 Computer vision

The D435 is mounted on the gripper, so every detection is converted into the robot's base frame using the camera pose at the moment the image was taken. Each image passes through five stages.

| Stage | Purpose |
| --- | --- |
| YOLO detection (Wide) | A custom YOLO26n model finds USB-A and RJ45 cable heads and ports in the colour image (confidence ≥ 0.3), and depth gives each one a rough 3D position |
| Depth geometry | Finds the port boxes as raised blocks that sit above the surface of the table (this is used for determining the close YOLO scan heights above the table and above the port boxes) |
| YOLO detection (Close) | The same model is run again from close above the chosen cable or port. The threshold is still 0.3, but detections at this range typically have a confidence of 0.7 or more, and depth gives each one a more accurate 3D position |
| Fusion | The cable outline next to a cable head gives the direction it points, which sets the gripper's orientation for the grasp. Port height and angle come from the top of the box |
| Confirmation | A target is only used once 3 images, taken with the arm still, place it in the same spot (within 2 cm). Cable and port types are taken from the close-up |

From this, vision supplies the grasp pose, the port target, the choice of box, and which ports are already filled. Example YOLO and depth detections are shown in Figures 5 and 6.

| | |
| --- | --- |
| <img src="README%20Images/YOLO-Detection.png" alt="YOLO detections" height="340"> | <img src="README%20Images/Depth%20Based%20Box%20Images.png" alt="Depth-based detections" height="340"> |
| *Figure 5. YOLO detections.* | *Figure 6. Depth-based detections.* |

#### Model training

The model was fine-tuned from the pretrained YOLO26n on 125 labelled D435 frames from the lab (100 training, 25 validation), at 640 px with a batch size of 16 for 100 epochs, keeping the best epoch (55). Training used the default Ultralytics augmentation (colour, translation, scale, horizontal flip and mosaic), with rotation raised to ±180° because cables lie at any angle on the table.

| Model | Precision | Recall | mAP50 | mAP50-95 | Correct type |
| --- | --- | --- | --- | --- | --- |
| YOLO26n (fine-tuned) | 0.94 | 0.96 | 0.97 | 0.68 | 48 / 49 |

These results are from the 25 validation images. mAP50 scores detections whose bounding box overlaps the ground truth by at least 50%, while mAP50-95 averages stricter overlaps up to 95%, so it rewards tighter bounding boxes. At the robot's 0.3 confidence threshold, no object was ever given the wrong type, and only one RJ45 cable head was missed. The lower mAP50-95 score shows the bounding box positions are less precise than the labels, which is why the close-ups and depth refine each position before it is used.

Figure 7 shows the training and validation losses and the validation metrics over the 100 epochs, and Figures 8 and 9 show the confusion matrices on the validation images, as counts and normalised by true class. The matrices were generated at a much lower confidence threshold than the 0.3 the robot uses, so their background column counts low-confidence detections that the robot ignores. This is why they show many more false detections than the precision in the table above.

![Training results per epoch](README%20Images/EPOCH-results.png)
*Figure 7. Training and validation losses, precision, recall and mAP per epoch.*

| | |
| --- | --- |
| ![Confusion matrix](README%20Images/confusion_matrix.png) | ![Normalised confusion matrix](README%20Images/confusion_matrix_normalized.png) |
| *Figure 8. Confusion matrix (counts).* | *Figure 9. Confusion matrix (normalised).* |

### 3.2 Custom end-effector

#### End-effector design

Our custom end effector combines the following components.
- A custom servo-driven double rack-and-pinion gripper
- PTFE tubing linear rails
- A novel spring-assisted scoop that fixes the gripped cable's orientation
- A force-sensing resistor (FSR) inside a TPU pad in the gripper jaw
- A D435 depth camera beside the gripper, on a 150 × 90 × 5 mm mounting plate bolted to the UR5e flange

All of the CAD was modelled collaboratively in Onshape, starting from the fixing points of the supplied mounting plate. Figures 10 and 11 show a CAD render and an exploded view of the assembly.

| | |
| --- | --- |
| ![CAD render](README%20Images/CAD%20Model.png) | ![Exploded view](README%20Images/CAD%20Exploded%20View%20GIF.gif) |
| *Figure 10. CAD render of the end effector gripping a USB-A cable.* | *Figure 11. Exploded view of the assembly.* |

Figures 12 and 13 show the finished end effector on the UR5e. The D435 sits on the left of the mounting plate, and the terminal block that connects the gripper to the junction box is on the right.

| | |
| --- | --- |
| <img src="README%20Images/RealGripperCloseUp.jpg" alt="The assembled end effector on the UR5e" height="340"> | <img src="README%20Images/CableInGripper.jpg" alt="RJ45 cable head held in the gripper beside the port box" height="340"> |
| *Figure 12. The assembled end effector mounted on the UR5e.* | *Figure 13. The end effector holding an RJ45 cable head beside the seven-port box.* |

Every part of the end effector is listed in Table 1, with item numbers that are used in the assembly steps below. Items 16 and 17 are the electronics shown in the schematic (Figure 15).

*Table 1. Bill of materials for the end effector.*

| Item | Part | Qty | Notes |
| --- | --- | --- | --- |
| 1 | Main housing | 1 | Printed (Front Housing STL) |
| 2 | Servo housing | 1 | Printed (Back Housing STL) |
| 3 | Left finger | 1 | Printed, top rack |
| 4 | Right finger | 1 | Printed, bottom rack |
| 5 | TPU pad | 1 | Printed in TPU, covers the FSR |
| 6 | Spur gear | 1 | Printed, 10 teeth, drives both racks |
| 7 | PTFE tube | 4 | 4 mm diameter, linear rails |
| 8 | Spring | 1 | Holds the cable against the scoop |
| 9 | SunFounder SF3218MG servo | 1 | Provided |
| 10 | FSR | 1 | Force-sensing resistor |
| 11 | M3 × 40 countersunk bolt | 1 | Spring bolt |
| 12 | M3 hex nut | 1 | Spring bolt nut |
| 13 | M3 washer | 1 | Gear washer |
| 14 | M3 × 8 countersunk bolt | 9 | Housing, servo and gear fixings |
| 15 | M3 heat-set insert, 6 mm | 8 | Pressed into the housings |
| 16 | Teensy 4.1 | 1 | Provided microcontroller |
| 17 | 10 kΩ resistor | 1 | FSR voltage divider |

The printed parts are made directly from the STL files, so the engineering drawing (Figure 14) gives the main dimensions for fitting and mounting.

![Engineering drawing](README%20Images/CAD%20Engineering%20Drawing%20png.png)
*Figure 14. Engineering drawing of the end effector with its main dimensions ([PDF](README%20Images/CAD%20Engineering%20Drawing%20pdf.pdf)).*

In the robot model used for planning and visualisation, the gripper is drawn from the CAD meshes, while collisions are checked against simpler boxes around the plate, body, fingers and camera. MoveIt plans every grasp and insertion for a `gripper_tcp` frame between the finger pads, 156 mm below the flange face.

#### Electronics wiring diagram

The provided Teensy 4.1 drives a SunFounder SF3218MG 20 kg servo and reads an FSR for grip feedback, wired as in Figure 15. The Teensy and the FSR's 10 kΩ divider resistor sit on a breadboard, wired through screw terminal blocks to a junction box supplied with the robot, which also holds the servo's power supply. The box connects to the mounting plate, so the gripper plugs in there with no loose wires across the table.

![Gripper schematic](README%20Images/gripper_schematic.png)
*Figure 15. Gripper electronics schematic ([PDF](README%20Images/gripper_schematic.pdf)).*

#### Firmware flowchart

The Teensy connects to the `gripper_controller` node over USB serial. The node sends OPEN, CLOSE, HOME, REARM and STOP commands as JSON, and the Teensy streams the FSR reading back every 100 ms (Figure 16).

![Firmware state chart](README%20Images/firmware_statechart.drawio%281%29.svg)
*Figure 16. Gripper firmware states and the FSR closing loop in the ROS node.*

The Teensy's 12-bit ADC reads the FSR in 4096 steps of about 0.81 mV. An empty jaw reads about 3 steps, and a firmly gripped cable read above 710, with USB-A reading higher than RJ45. The grip threshold was therefore set at 700 steps (564 mV), which corresponds to an approximate grip force of 1 N.

#### Assembly

The printed parts (items 1-6) come from the STL files in [`gripper/STL`](gripper/STL). The housings, fingers and gear were printed in PLA with 5 layer lines and 15% infill, to keep the weight low without losing strength. The pad that grips the cable and covers the FSR was printed in TPU at 100% infill. The servo is set to its HOME angle (90°) before the gear is fitted, so a HOME command always gives the same jaw opening and the open and close positions stay consistent. Item numbers refer to Table 1.

1. Press the heat-set inserts (15) into the housings with a soldering iron.
2. Wire the servo, FSR and Teensy as in the schematic (Figure 15). The servo has its own 4.8-7.2 V supply in the junction box and shares its ground with the Teensy, and the FSR runs from the Teensy's 3.3 V.
3. Bolt the servo (9) into the servo housing (2) with M3 × 8 bolts (14).
4. After flashing the Teensy (Section 4.3), set the servo to its HOME angle.

   ```bash
   /usr/bin/python3 firmware/test_gripper.py servo --rearm --command HOME
   ```

5. Fix the spur gear (6) to the servo shaft with an M3 × 8 bolt (14) and the washer (13).
6. Place the L-shaped fingers (3, 4) in the servo housing with their racks meshing with the gear and their bottom faces level, so the gear tooth sits in the third tooth gap from the free end of each rack.
7. Slide the PTFE tubes (7) through the housing walls and fingers to form the rails, then bolt the main housing (1) over them with M3 × 8 bolts (14).
8. Place the FSR (10) diagonally in the slot of the right finger (as seen facing the main housing), and press-fit the TPU pad (5) over it.
9. Place the spring (8) over the M3 × 40 bolt (11) in the main housing's channel, head facing the table, and loosely fit the nut (12) on top. The bolt should lift when pressed and spring back, so it holds a gripped cable against the scoop.
10. Fix the main housing's mount to the mounting plate with the provided fixture. In our setup the plate and D435 were already fixed to the UR5e flange.
11. Check that the rack and pinion travels freely and that the FSR separates contact from noise, using the commands below.

    ```bash
    /usr/bin/python3 firmware/test_gripper.py servo --rearm --command OPEN --angle-deg 130
    /usr/bin/python3 firmware/test_gripper.py servo --rearm --command CLOSE --angle-deg 60
    /usr/bin/python3 firmware/test_gripper.py sensor --seconds 15
    ```

### 3.3 System visualisation

The system is visualised in two ways. RViz shows a 3D model of the robot, including each planned movement before it is executed, and a browser dashboard gives the operator a single interface for operating the system and supervising its sensors.

#### RViz

RViz shows the live UR5e and gripper, the MoveIt planning scene, and every detected cable and port, labelled with its type and confidence. This shows that the robot's model matches what the camera sees, and that every move is planned around the real objects.

![RViz visualisation](README%20Images/RVIZ-Visualisation.png)
*Figure 17. RViz during a run.*

#### Browser dashboard

The dashboard is served locally on the robot PC at `http://localhost:8000`. Its main view (Figure 18) is used to run the system.

![Dashboard main view](README%20Images/Dashboard-Visualisation.png)
*Figure 18. Dashboard main view during a run.*

| Part | Use |
| --- | --- |
| Workspace map | Top-down map drawn to scale from the same data as RViz. Click a cable and then a port to choose the pair. Filled ports are marked |
| Camera streams | Live YOLO and depth detections |
| Insert one cable, Insert all cables | Start an automatic run, or a semi-automatic one after choosing on the map |
| Next stage | Step through the mission one stage at a time |
| Stop | Halt the arm at any point |
| Home | Open the gripper and return the arm to its Home (scan) pose between stages |
| Continue, Reset all | Start the next cable after a stop, or reopen every port |
| Stage list | The current stage and the result of each |

Below the main view, the debugging panels (Figure 19) show the sensor readings the closed loop acts on (Section 3.5).

![Dashboard debugging panels](README%20Images/Dashboard-Debugging.png)
*Figure 19. Dashboard debugging panels during a run.*

| Part | Use |
| --- | --- |
| Wrist force chart | Live Fx, Fy and Fz from the UR5e, showing the table contact and the insertion force |
| FSR chart | The grip reading as the gripper closes and lifts |
| Gripper controls | Open, close or home the gripper by hand |
| ROS log | Messages from every node, including retries and failure reasons |

### 3.4 Motion planning

All motion goes through a C++ MoveIt 2 node. It plans every move against a collision scene containing the table, the safety planes, the detected port box and, once gripped, the cable head, and only executes once execution is enabled and the scene is ready, so every path can first be checked in RViz or in simulation.

#### Free-space moves

Moves between poses are planned to be short and repeatable rather than optimal. The goal pose is solved from several starting guesses, keeping only collision-free solutions in one arm configuration (elbow up), and the one nearest the current joint angles is used, so the arm never flips between configurations. The planners are then tried in order until one finds a collision-free path.

1. **Pilz PTP.** The arm moves in a straight line in joint space, much like a `movej` command on the UR pendant.
2. **Two PTP segments.** If the direct joint-space line is blocked, the move is split into two PTP segments.
3. **OMPL RRTConnect.** The RRT planner is only used as a last resort, or if Pilz is not available on the robot PC.

#### Straight-line moves

The descent to the cable, the lift afterwards and the insertion into the port must all follow a straight line. They are planned as Cartesian paths with the inverse kinematics (IK) solved every 2 mm, and run at slow speed. A path that would take the tool centre point (TCP) off the line or near a singularity is rejected before the arm moves. Moves that use contact sensing are shown in orange in Figure 4 and covered in Section 3.5.

### 3.5 Closed-loop operation

As shown in the mission state machine (Figure 4), four feedback loops let the robot adapt to the real workspace in real time instead of following fixed positions.

| Feedback | Sensor | How behaviour adapts |
| --- | --- | --- |
| Vision | D435 camera | • Cable re-detected for type and position up close before the grasp<br>• Port re-detected above the overall port box, then directly above the port<br>• Cables and boxes can be moved between cycles |
| Table contact | UR5e wrist force sensor | • Descent stops at a 4 N change in force<br>• Gripper closes while flush with the table |
| Grip force | FSR in the gripper jaw | • Closes the servo to 60°, then in 2° steps until the FSR reaches the grip threshold<br>• Stops early at a servo angle of 35° or if the FSR reading stops changing<br>• A dropped cable triggers a retry |
| Insertion | Wrist force sensor and TCP position | • Cable head pressed in slowly until the force reaches 25 N (USB-A) or 40 N (RJ45)<br>• Seated once it travels 6 mm past first contact (USB-A) or 10 mm into the port (RJ45)<br>• If it lands on the box surface instead, up to 56 nearby points within 8 mm are tried, nearest first |

When a loop cannot reach its condition, the stage fails and is retried or recovered as described in Section 2.3.

## 4. Installation and Setup

The program can be run using a simulation, in which case setup only requires Sections 4.1 and 4.2. For full operation on a real robot, all of Section 4 should be followed.

### 4.1 Requirements

- A computer running Ubuntu 22.04 LTS and [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html).
- For the real robot, a UR5e with the mounting plate, Intel D435 and junction box supplied on it, and the gripper assembled as in Section 3.2.
- For the real robot, the computer needs three free ports.

| Port | Connects to |
| --- | --- |
| Ethernet | UR5e |
| USB 3 | D435 |
| USB | Teensy 4.1 |

### 4.2 Software installation

1. **Install the base packages.**

   ```bash
   sudo apt update
   sudo apt install git ros-humble-desktop ros-humble-ur \
     python3-colcon-common-extensions python3-rosdep python3-pip \
     xvfb x11vnc novnc websockify
   ```

2. **Clone the repository and install its ROS dependencies.** `rosdep` installs everything declared in the package manifests, including MoveIt 2, the Pilz planner, the RealSense driver and the dashboard servers.

   ```bash
   git clone https://github.com/UNSW-MTRN4231/MTRN4231-A-3-Cablebot.git ~/cablebot_ws
   cd ~/cablebot_ws
   source /opt/ros/humble/setup.bash
   sudo rosdep init    # first use on this computer only
   rosdep update
   rosdep install --from-paths src --ignore-src -y --skip-keys ament_python
   ```

3. **Build the workspace.**

   ```bash
   PYTHONNOUSERSITE=1 colcon build --symlink-install
   ```

4. **Install the YOLO runtime.** PyTorch (CPU version) and Ultralytics (about 850 MB together) are installed into a private folder that only the YOLO node uses. This keeps them from replacing the NumPy and OpenCV versions that ROS depends on. The last line checks that the runtime loads.

   ```bash
   T=~/.local/share/cablebot_yolo
   /usr/bin/python3 -m pip install --no-cache-dir --target $T \
     --index-url https://download.pytorch.org/whl/cpu \
     --extra-index-url https://pypi.org/simple \
     "torch==2.14.1" torchvision "numpy<2"
   /usr/bin/python3 -m pip install --no-cache-dir --no-deps --target $T \
     "ultralytics==8.4.208" ultralytics-thop tqdm polars
   PYTHONPATH=$T /usr/bin/python3 -c "import ultralytics, torch; print('YOLO runtime OK')"
   ```

5. **Check the installation without hardware.** This runs a full cable cycle on a simulated UR5e with a rendered camera and should end with `MISSION COMPLETE`. The YOLO model does not detect rendered images, so the simulation finds cables and ports from depth geometry alone (Section 3.1).

   ```bash
   scripts/cablebot.sh sim-run
   ```

No environment variables need to be set by hand, because `scripts/cablebot.sh` sources ROS and the workspace itself.

### 4.3 Hardware setup

- **UR5e.** Connect it by Ethernet and give the computer a static address on the robot's subnet (lab robot `192.168.0.100`, our computer `192.168.0.77`). Check that the pendant payload matches the plate, D435 and gripper, then select **Remote Control** so the driver can send its own program (headless mode). The usual External Control URCap program is not needed. `ping 192.168.0.100` should get replies.
- **D435.** Connect it to a USB 3 port. `rs-enumerate-devices` should list the camera.
- **Teensy 4.1.** Flash it before assembly step 4 (Section 3.2). Install the [Teensy udev rules](https://www.pjrc.com/teensy/00-teensy.rules), run `sudo usermod -aG dialout $USER` and log in again. Upload [`teensy_gripper.ino`](firmware/teensy_gripper/teensy_gripper.ino) with Teensyduino and ArduinoJson 7 (using Teensy 4.1, and USB type **Serial**). Then connect it by USB, plug the gripper terminal housings into the plate connector and check that the servo supply in the junction box is on. `ls /dev/serial/by-id/` should list `usb-Teensyduino_USB_Serial_<number>-if00`.
- **Workspace.** Place the cables and port boxes (200 × 80 × 120 mm, ports facing up) in the camera's view from the program's home position, with box centres about 0.52-0.55 m in front of the robot base. The boxes and cables should appear on the dashboard map.

### 4.4 Configuration and calibration

All real-robot settings are in [`config/local/bringup.yaml`](config/local/bringup.yaml), with tool and camera geometry in [`gripper.yaml`](src/cablebot_description/config/gripper.yaml) and [`workcell.yaml`](src/cablebot_description/config/workcell.yaml). The defaults in [`bringup.yaml`](src/cablebot_bringup/config/bringup.yaml) run the simulated robot with execution disabled. On a new setup, the following steps should be followed.

1. **Set the setup values.** These are `robot_ip`, `gripper_serial` (the Teensy's full path, given by `/dev/serial/by-id/` followed by the name listed in Section 4.3) and the port box size `box_length`, `box_width` and `box_top`. The table and safety planes in [`simulation_scene.yaml`](src/cablebot_description/config/simulation_scene.yaml) must match the real bench.
2. **Home pose.** `named_targets.home` sets our custom Home position. It holds the gripper pointing down about 0.64 m above the base, so the camera sees the whole workspace. Ours is [2.10, -102.55, 78.16, -65.59, -90.00, 1.89]°, stored in radians in the file.
3. **Robot kinematics.** [`config/local/ur5e_calibration.yaml`](config/local/ur5e_calibration.yaml) holds the published UR5e dimensions, which we used. For better accuracy, this can be replaced with the specific arm's factory calibration.

   ```bash
   source scripts/env.sh
   ros2 launch ur_calibration calibration_correction.launch.py \
     robot_ip:=192.168.0.100 \
     target_filename:="$PWD/config/local/ur5e_calibration.yaml"
   ```

4. **Gripper TCP and cable head.** Measure from the arm's flange to the centre between the finger pads and set `tcp.xyz` in `gripper.yaml` (ours is 156 mm below the flange). Measure the nominal size of the cable head and set `payload_dimensions`, then set `payload_offset` so the box's front end sits at the tip of the gripped cable head.
5. **Camera.** The camera's position and angle on the flange (the hand-eye transform) are set in `workcell.yaml` and are assumed to be calibrated. To check them, place a cable head below the TCP, raise the arm about 30 cm and confirm that the detection in RViz is within 5 mm of where the TCP was.
6. **Gripper.** Set `open_angle_deg` and `close_angle_deg` (ours are 130° and 60° respectively). Read `force_raw_adc` with `scripts/cablebot.sh gripper-telemetry`, first with the jaws empty, and then holding each cable type. Using this, set `fsr_close_threshold` above the empty reading and below the lowest reading of either cable type (we set ours to 700).
7. **Port offsets.** If cable heads land consistently to one side of a port, correct `port_offset_usb_a` or `port_offset_rj45` (metres along the base x and y axes).
8. **Confirm.** Set `pickup_orientation_calibrated` and `payload_geometry_configured` to `true`.

## 5. Running the System

Every command runs from the repository root through `scripts/cablebot.sh`, which sets up the environment itself.

| Command | Runs |
| --- | --- |
| `web-real` | The real robot, operated from the web dashboard |
| `real-run` | The real robot from the terminal, inserting one cable |
| `sim-run` | The simulation from the terminal, inserting one cable |
| `web` | The dashboard alone, from which a simulation can be started |

### 5.1 Real robot

The main operation on the robot uses the command:

```bash
scripts/cablebot.sh web-real
```

This checks the hardware and configuration, starts every node, powers on the UR5e and sends its program if needed. It also opens the dashboard at `http://localhost:8000`, and a separate RViz window.

With reference to the dashboard's main view (Figure 18), the main workflow is as follows:
- Optionally, choose a cable and a port on the map. If none are chosen, the program chooses the cable nearest the robot base, and the leftmost free port of its type on the nearest port box.
- Pressing **Insert one cable** or **Insert all cables** progresses automatically through every stage from scanning to insertion. A choice on the map applies to one cable, so **Insert all cables** chooses the following cables automatically. Alternatively, **Next stage** steps through each stage one at a time.
- If the program must be stopped, pressing **Stop** halts the arm and ends the run, locking further movement until **Continue** or **Home** is pressed. This is just a software stop, and the physical emergency stop should still be used for safety purposes.
- If the robot is stopped, in between stages, or otherwise not doing anything, pressing **Home** opens the gripper and moves the arm back to the custom Home position. Any cable in progress is abandoned, so a held cable is dropped.
- Pressing Ctrl-C in the terminal the program started from stops the session and the dashboard.

To run without the dashboard, `scripts/cablebot.sh real-run` makes the same hardware and configuration checks (see Section 5.5), counts down 5 s and inserts one automatically chosen cable without any additional input necessary.

### 5.2 Simulation

```bash
scripts/cablebot.sh sim-run
```

This runs one cable cycle on a simulated UR5e with a rendered camera and a simulated gripper. To use the dashboard here, run `scripts/cablebot.sh web`, choose **Sim** and press **Start**. The same workflow described in Section 5.1 works here.

### 5.3 Command options

Options are added to the end of a command, for example `scripts/cablebot.sh web-real velocity_scale:=0.1`.

| Option | Applies to | Effect |
| --- | --- | --- |
| `velocity_scale:=SCALE` | web-real, real-run, sim-run | Scales free-space speed from 0 to 1 (real robot has a scale of 0.2 by default, but is at most 0.3 for safety) |
| `bringup_config:=PATH` | web-real, real-run, sim-run | Uses the configuration file at `PATH` |
| `desktop_rviz:=false` | web-real, web | Starts without the RViz window to reduce computer load |
| `--exit` | real-run, sim-run | Shuts the program down when the mission ends |
| `sim_scene:=`<br>`cx,cy,cyaw,bx,by,byaw` | sim-run | Determines the 2D pose of the simulated cable and port box (in metres and degrees) |
| `sim_cable_type:=rj45` | sim-run | Simulates an RJ45 cable instead of USB-A |

`scripts/cablebot.sh help` lists every command.

### 5.4 Expected behaviour and output

Each run follows the stages displayed in Figure 4, ending with the cable head seated in the port and the arm back at Home. The dashboard's stage list ticks off each stage, and the filled port is marked on the map. If a stage still fails after multiple retries, the run stops and the reason is shown instead (Section 2.3). Running the program with the terminal commands (`real-run` and `sim-run`), each stage and result is printed as below.

```text
Waiting for the robot and collision scene...
Running the mission (simulation; no hardware is used).
  stage: home
  stage: scan_workspace
  ...
  stage: retreat
  stage: return_home
MISSION COMPLETE: 'Cable cycle complete: inserted, released, robot at home'
```

After a miss, the port search tries up to 56 nearby points before the cable head is seated or before recording a failure. Additionally, for each run, the full log, including the table contact height, FSR readings, and insertion force for each cable, is saved in `log/`.

### 5.5 Troubleshooting

| Symptom | Fix |
| --- | --- |
| `web-real` or `real-run` refuses to start | The error message says what failed. Typical fixes are connecting a missing device, installing the YOLO runtime, or setting the confirmations in Section 4.4, step 8 |
| No camera image, slow detections, or "No fresh, confident … observation" | Check the D435 is on USB 3, not USB 2 (`480M` in `lsusb -t`), and replug it if not. If detections are still slow, the computer is overloaded, so close other programs like RViz, or run with `desktop_rviz:=false` |
| "Robot program is not running" | Set the pendant to Remote Control. After a protective stop, clear it on the pendant and press **Continue** |
| Gripper does not respond | Close any other program using the serial port, such as the Arduino Serial Monitor, and check the Teensy is connected |
| "blocked after 2 rescans" | Move the port box centre to about 0.52-0.55 m in front of the robot base |
| Failed to insert a cable after the maximum tries | The cable head may be upside down, or the port target is off. Lay the cable the other way up, correct the port offset (Section 4.4, step 7), or check the local lighting conditions |
| Dashboard camera panels stay empty | Reload the page |
| `sudo rosdep init` says the file exists | Skip it and run `rosdep update` |

Subsystem test procedures are in [`docs/PICKUP_TESTING.md`](docs/PICKUP_TESTING.md) and [`docs/MOTION_PLANNING.md`](docs/MOTION_PLANNING.md).

## 6. Results and Demonstration

### 6.1 Design outcomes

Cablebot demonstrated autonomous pickup and insertion of USB-A and RJ45 cables on the physical UR5e, with additional simulation testing across varying workspace configurations.

| Design goal | Demonstrated outcome |
| --- | --- |
| Autonomous cable pickup | Successful acquisition of both cable types without predefined cable coordinates |
| Adaptive port insertion | Sequential insertion of USB-A and RJ45 cables without fixed port coordinates, including selection between two independently positioned port boxes |
| Failed insertion detection | Unsuccessful contact with the port box was detected through force feedback. A minimum insertion depth of 10 mm was introduced to address false RJ45 seating detection |
| Automated operation | Single-command deployment with real-time RViz and browser-based visualisation |

Figures 20 to 23 show these outcomes on the real robot, from the grasp through to the seated cable head.

| | |
| :---: | :---: |
| <img src="README%20Images/GripperBeforeGripping.png" alt="Gripper on the table over a cable head, jaws open" width="379"> | <img src="README%20Images/GripperAfterGripping.png" alt="Gripper closed on the cable head" width="398"> |
| *Figure 20. Gripper lowered to the table over an RJ45 cable head, before closing.* | *Figure 21. Gripper closed on the cable head.* |
| <img src="README%20Images/GripperAbovePort.png" alt="Cable head held above the port box" width="384"> | <img src="README%20Images/GripperInsertedCableInPort.png" alt="Cable head inserted in the port" width="393"> |
| *Figure 22. Cable head turned to point down above the port.* | *Figure 23. Cable head inserted in the port.* |

### 6.2 Quantitative performance

Measurements were obtained from physical robot session logs. The first table gives values from individual runs, and the second gives repeatability across all of the logged runs.

| Performance metric | Measured result |
| --- | --- |
| TCP height | Measured finger-tip clearance of 30-32 mm against a commanded height of 30 mm |
| Table height discrepancy | 4.3-5.8 mm below the modelled surface, automatically compensated through wrist force feedback |
| Port localisation discrepancy | 1-4.5 mm between the visually estimated position and the opening located through force-guided search |
| USB-A insertion | Successful first press, 12.2 mm travel following initial resistance, final force of 25.8 N |
| RJ45 insertion | Successful first press, 13.3 mm travel, final force of 35.7 N (the RJ45 stop force was 35 N for this run and was later raised to 40 N) |
| Insertion recovery | 3-22 presses at approximately 4 s per press |
| FSR response | 713-1062 ADC counts with a cable head held, compared with 2-3 when empty |
| YOLO inference time (CPU) | Approximately 30 ms per image |
| Detection age under full system load | 1.2-1.5 s |

The repeatability figures below were counted from the 54 real-robot session logs recorded over four lab days. Settings such as stop forces, port offsets and the search radius were still being tuned between these runs, so they describe the system during development and are not a controlled trial.

| Repeatability metric | Result across the logs |
| --- | --- |
| Table contact height found by force | 48 grasps: median TCP height 5.7 mm, standard deviation 1.9 mm, with 34 of 48 within 1 mm of the median |
| Cable position, overhead scan against close-up | 53 cables: median difference 5.1 mm (mean 8.8 mm) |
| Port position, box view against view from directly above | 6 ports: mean difference 0.8 mm, largest 1.2 mm |
| Insertions accepted by the force check | 22 of 29 completed checks (76%): RJ45 17 of 22, USB-A 5 of 7 |
| Accepted on the first press | 3 of the 22, with the other 19 needing the port search |
| Opening found by the search, distance from the first target | 19 searches: median 2.8 mm, largest 9.4 mm |
| Port search duration | 19 searches: median 54 s, from 6 s to 167 s |

The force check accepting an insertion is not the same as a confirmed connection. On at least two of these runs the operator saw that an accepted RJ45 cable head was not fully latched, which is what led to the 10 mm minimum depth. Of the 7 rejected insertions, 3 found no opening within the search radius, 2 found an opening but could not reach full depth, and 2 made no contact.

Motion planning refinements reduced joint travel per cycle from approximately 50 rad to 17-30 rad, representing a reduction of 40-66%.

All 12 tested cable and port-box configurations completed the simulated mission, with cable head direction errors ranging from 1° to 8°. Simulation relied on depth-based perception rather than YOLO, allowing mission execution and geometric localisation to be evaluated independently of the trained detection model.

### 6.3 Robustness and adaptability

The integration of visual perception, motion planning and force feedback enabled the system to recover from several sources of uncertainty during operation.

| Failure condition | Recovery mechanism |
| --- | --- |
| Incorrect initial cable type | Close-range visual refinement |
| Incorrect port-box selection | Rescanning and alternative box selection |
| Unreachable insertion approach | Alternative approach direction or port-box selection |
| Cable head misaligned with the port | Force-guided local search |
| Interrupted UR5e control program | Program restart in the absence of a safety stop |
| Teensy communication dropout | Gripper node restart |

A key feature of Cablebot is its ability to use wrist force feedback as a secondary perception mechanism. The localised insertion search accommodates millimetre-scale localisation discrepancies, reducing reliance on precise visual alignment. Operator-directed target selection provides additional flexibility when automatic cable head recognition fails.

The demonstration video from Section 1 (Figure 1) is repeated below as evidence of the force-guided insertion. It shows the wrist force feedback being used to plug a USB-A and an RJ45 cable head precisely into their ports.

**High Resolution Youtube Link**: https://youtu.be/498u67IUSSM

https://github.com/user-attachments/assets/aebc9a69-7e5b-49d3-97aa-2aa5bf93d782

Insertion success is inferred from force and displacement feedback. Electrical connectivity is not independently verified during autonomous operation.

## 7. Discussion and Future Work

### 7.1 Engineering challenges

The table below lists the main challenges, how each was addressed, and what the fix cost. The results quoted are from Section 6.2.

| Challenge | How it was addressed | Result and trade-off |
| --- | --- | --- |
| **Port position.** Vision placed each port 1-4.5 mm from its real opening, which is too far to insert blind | • Insertion checked by wrist force and travel<br>• Port search over 56 points after a miss<br>• Search start learned from earlier insertions in the session | • 22 of 29 insertions accepted<br>• Only 3 seated on the first press, so the search is doing most of the work<br>• Each search costs a median of 54 s, and presses on the box surface at up to 28 N |
| **Table height.** The table was 4.3-5.8 mm below its modelled height, so a fixed grasp height missed the cable | • Descent to the cable stops on a 4 N change in wrist force | • Contact height repeatable to 1.9 mm over 48 grasps<br>• The descent is slow, and the fingers touch the table on every grasp |
| **Arm motion.** The sampling planner gave long, twisting paths with wrist flips near the table | • Goal chosen in one arm configuration, nearest the current joints<br>• Pilz PTP moves tried before RRTConnect<br>• Straight-line paths rejected if they leave the line | • Joint travel per cycle reduced from about 50 rad to 17-30 rad<br>• Fewer poses are reachable, so the port box must sit about 0.52-0.55 m from the base |
| **False seating.** An RJ45 latch flexing on the box surface looked like a successful insertion | • Separate stop forces for USB-A and RJ45<br>• Lower force limit until the cable head is in an opening<br>• 10 mm minimum depth for RJ45 | • Misses on the surface are now detected and searched<br>• The stricter rule also rejected 2 insertions that found the opening but could not reach full depth |
| **Grip confirmation.** The FSR read 713-1062 with a cable head held and 2-3 when empty, but an RJ45 did not always press on the pad | • FSR used to guide how far the gripper closes<br>• Closing also stops at a servo limit or when the reading stops changing | • USB-A grips are confirmed reliably<br>• An RJ45 grip cannot be confirmed from the FSR alone |
| **Computer load.** With YOLO on the CPU, RViz and the dashboard running together, detections arrived 1.2-1.5 s old and were rejected as stale | • Lighter RViz layout and a 2D dashboard map<br>• Detections accepted only from images taken after the arm stopped | • Scans complete under full load<br>• Each scan waits longer for 3 agreeing images |

The view of a port from above the box and the view from directly above the port agreed to within 1.2 mm, while the opening found by the search was a median of 2.8 mm from the target. The detections are therefore repeatable, and most of the port error comes from the robot and camera calibration (Section 4.4, steps 3 and 5) instead of from YOLO. This is why the search was needed on 19 of 22 accepted insertions, and why calibration is the first item for Version 2.0.

### 7.2 Future work

The improvements below are what we would change for a second version, each matched to the result or limitation that it would address.

| Improvement | Result or limitation it addresses |
| --- | --- |
| Locate the port accurately on the first try, with a factory kinematic calibration of the UR5e and a measured hand-eye transform | The 1-4.5 mm port error, which left only 3 of 22 insertions seated on the first press |
| A more efficient port search, sliding the cable head across the surface under the UR5e's force mode instead of lifting and pressing at each point | Searches of 56 separate presses at about 4 s each, with a median of 54 s |
| A model trained on more varied lighting, with more frames, box types and backgrounds, and run on a GPU | Missed and mislabelled cable heads when the lighting changed, and detections 1.2-1.5 s old |
| A second, fixed camera that watches the whole workspace | The wrist camera cannot see the port during insertion, so a connection is judged by force alone, and the scene is only updated from the Home pose |
| Operator protection inside the robot's working envelope, where a detected hand or foreign object pauses the arm and notifies the operator on the dashboard | Stop is a manual software button, and nothing currently detects a person reaching into the workspace |
| Detecting which way up the cable head is (USB-A tongue, RJ45 latch) | Searches that find no opening because the cable head is upside down |
| More cable head and port type support | Extends the task beyond the two cable and port types demonstrated |
| Unplugging a cable, by gripping the seated cable head, releasing the RJ45 latch and pulling it straight out with the same force check | The robot can only insert, so a cable in the wrong port, or a port that must be freed, needs an operator to remove it by hand |

### 7.3 What makes the approach effective

- **Force as a second sensor.** Vision only has to place the cable head within a few millimetres of the port. The wrist force sensor then finds the table, checks the insertion and locates the opening, so a vision error leads to a short search instead of a failed insertion.
- **One mission for the real robot and the simulation.** The mission logic is a state machine that is unit-tested without ROS and uses the same services on the real robot, the simulated robot and the mock backend. All 12 simulated layouts completed before the same code ran on the UR5e.
- **Operator in the loop.** The dashboard map shows what the robot has detected, and one click overrides its choice of cable and port. This kept the system usable when a cable head was mislabelled or not recognised.
- **Recovery before failure.** Each stage is retried, a blocked approach triggers a rescan, and a stopped robot program is restarted, so most faults in Section 6.3 were cleared without restarting the run.

## 8. Contributors and Roles

Each member led one area of the project, listed below. Everyone shared the integration, the testing on the real UR5e and the rest of this README.

| Member | Primary responsibility | Main contributions |
| --- | --- | --- |
| James Lu | System architecture, state machine logic, manufacturing and electronics | • Package layout and the interfaces between the nodes (Figure 2)<br>• Mission state machine and its retry and recovery behaviour (Section 2.3)<br>• Closed-loop table contact, grip and insertion logic (Section 3.5)<br>• Printing and assembling the gripper, and wiring the Teensy, servo and FSR (Section 3.2)<br>• Gripper firmware and its serial link to ROS<br>• Made a patented spring-loaded M3 Bolt cable presser|
| Safwan Hossain | Computer vision data handling and training | • Collecting and labelling the 125 D435 frames used for training<br>• Fine-tuning and validating the YOLO26n model (Section 3.1)<br>• The YOLO detector node for cable heads and ports |
| Ashwin Ragupathy | Motion planning and visualisation | • MoveIt 2 motion node, including the free-space planner order and the straight-line path checks (Section 3.4)<br>• Robot, gripper and workcell model with its collision scene<br>• RViz setup showing the live robot, planned paths and detections (Section 3.3) |
| Jared Garwood | End effector CAD and dashboard functionality | • Onshape model of the rack-and-pinion gripper, and proprietary scoop technology, with the engineering drawing and exploded view (Section 3.2)<br>• Browser dashboard, including the workspace map, cable and port selection, and the mission controls (Section 3.3) |

## 9. Repository Structure

```text
.
├── src/
│   ├── cablebot_bringup/      launch files, bringup.yaml, RViz configs, web dashboard, helper and simulation nodes
│   ├── cablebot_description/  URDF/xacro, gripper and workcell geometry, meshes
│   ├── cablebot_gripper/      Teensy serial host node and FSR-guided closing
│   ├── cablebot_interfaces/   custom msg / srv / action definitions
│   ├── cablebot_mission/      mission state machine, target selection, force-checked insertion
│   ├── cablebot_motion/       C++ MoveIt 2 motion endpoint
│   └── cablebot_perception/   YOLO detector, depth/geometry detection, pose estimator, model weights
├── firmware/                  Teensy 4.1 gripper firmware and bench-test scripts
├── gripper/                   end-effector CAD (STEP) and printable STL files
├── config/local/              real-robot configuration for our bench
├── scripts/                   cablebot.sh operator CLI, one-command run scripts, recording tools
├── tests/                     unittest suites (offline, ROS-graph, pseudo-terminal serial)
├── docs/                      testing guide, motion planning notes, dashboard notes, original design proposal
├── README Images/             figures and diagrams used in this README
├── cable_connect_check/       stand-alone Ethernet link check page for a Raspberry Pi
├── system_architecture.drawio editable architecture diagram, with PNG previews beside it
├── generate_architecture.py   renders and checks the architecture diagram previews
├── AGENTS.md                  implementation status and dated progress log
└── LICENSE
```

## 10. References and Acknowledgements

- [Universal Robots ROS 2 driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver), `ur_description` and `ur_moveit_config`.
- [MoveIt 2](https://moveit.picknik.ai/humble/index.html), including the Pilz industrial motion planner and OMPL.
- [Intel RealSense ROS wrapper](https://github.com/IntelRealSense/realsense-ros) and librealsense.
- [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) and PyTorch; OpenCV and NumPy.
- [rosbridge_suite](https://github.com/RobotWebTools/rosbridge_suite), [roslibjs](https://github.com/RobotWebTools/roslibjs) (vendored, BSD) and [web_video_server](https://github.com/RobotWebTools/web_video_server).
- [PJRC Teensy 4.1](https://www.pjrc.com/store/teensy41.html), ArduinoJson, and the Adafruit [FSR guide](https://learn.adafruit.com/force-sensitive-resistor-fsr/using-an-fsr).
- Table mesh and reference safety-box dimensions from [jacobRaw/MTRN4231_burger_bot](https://github.com/jacobRaw/MTRN4231_burger_bot) (table CAD by Riley Hackett, visualisation by Reynold Chu); see [`THIRD_PARTY.md`](src/cablebot_description/THIRD_PARTY.md).
- MTRN4231 supplied UR5e setup scripts, used as the reference for the real-robot connection.
- AI coding assistants (Claude Code) were used for parts of the implementation and documentation.
- A huge thanks to the MTRN4231 teaching staff and lab demonstrators for their guidance and lab access.
- We also want to give a special thanks to the recycling sorting robot group for giving us some of their grip tape!
