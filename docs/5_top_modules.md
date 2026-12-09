# Top Modules

Here you can find example top modules that have been designed for MoMo. Use them as a reference when you build your own top module. All modules attach to the base through the modular Harting connector, which carries power, USB and Ethernet.

## Manipulation Module

The manipulation module turns MoMo into a mobile manipulator. It carries a UFACTORY xArm6 robot arm with a gripper and an Intel RealSense D435 depth camera for grasp detection.

!!! warning "Open point: images and hardware details"
    Add a photo of MoMo with the manipulation module, the CAD/mounting details, how the arm is powered and connected, and where the camera is mounted.

### What It Can Do

- **Pick objects from a table**: the depth camera's point cloud is passed to [GPD](https://github.com/atenpas/gpd) (Grasp Pose Detection), which finds grasp poses for arbitrary objects without knowing what they are. MoveIt plans the arm motion.
- **Place objects** at a target position, for example into a box.
- **Joystick control of the arm**: holding the enable button and pressing the mode switch button moves the gamepad's control from the base to the arm. The arm then moves its gripper in Cartesian space (MoveIt Servo).
- **Mission control integration**: the arm is used through mission control features (`pick_object`, `place_object`, `home_arm`, `open_gripper`, `close_gripper`, `manipulator_bring_up`, `manipulator_bring_down`, `manipulator_remote_control`). State machines can combine them with driving, and an operator can take over the arm with the joystick at any time and hand back control afterwards.

### Software

The module uses three workspaces that must be sourced in this order:

```bash
source /opt/ros/jazzy/setup.bash
source ~/xarm_ws/install/setup.bash    # xarm_ros2: arm driver and MoveIt configuration
source ~/grasp_ws/install/setup.bash   # grasp_bridge and GPD
source ~/MoMo/install/setup.bash       # manipulation package and the rest of MoMo
```

The `manipulation` package in `robotics_base` connects the grasp pipeline to mission control. To test the arm on its own:

```bash
ros2 launch manipulation manipulation_hardware_bringup.launch.py
```

This starts the xArm6 with MoveIt, the RealSense camera, the camera-to-arm transform, the GPD server and the manipulation node. Then start one of the `test_manipulation_*.py` state machines in `mission_control/state_machine_definitions` to trigger the features.

With the full robot, use `momo_in_master_control_mocap.launch.py`. It starts the manipulation node together with navigation and mission control.

!!! warning "Open point: grasp_bridge and xarm_ws sources"
    `grasp_bridge` and the GPD integration live in a separate local workspace (`~/grasp_ws`) that is not part of any public repository yet. Decide where they will be published so others can rebuild the module.

## Perception Module

The autonomous navigation of mobile robots depends largely on reliable localization systems. Various environmental influences such as direct sunlight, reflection, map ambiguity, the movement of the robot, or dynamic obstacles can disrupt localization systems and jeopardize process reliability. A monitoring software will be developed and evaluated using data-driven models to detect and monitor these faults. The aim is to control the localization quality during operation, identify errors, and make adjustments to ensure the safety and efficiency of the robots. This includes collecting relevant environmental data, creating models to estimate the uncertainty of the robot pose, and using synthetic and real-world sensor data for modeling. The models are validated experimentally to ensure transferability to real application scenarios. The perception and localization module that will be used for data collection and validation is shown in the following figure.

<div style="text-align:center;">
<img src="../assets/perception_module.png" alt="perception-module-img" style="width:500px;">
</div>

The module is equipped with reflective markers (1) that a motion-capturing system uses to track the movement of the robot. Four light sensors (3) and four webcams (4) are mounted on the robot. Additional sensors are a 360-degree LiDAR (2), a tracking camera (6), and a depth camera (8). This research project utilizes some hardware that is very use-case-specific. The modular connector (7) allows mounting the localization module in seconds, enabling flexible cooperation with researchers requiring a different top module. The transmission of the motors allows accurate positioning and flexible kinematics, making it possible to investigate localization performance for various types of movements.

The **CAD parts and software** for the perception module can be found in the GitHub repository under the *humble-perception* branch. That software uses the old two-computer ROS 2 Humble setup.

!!! warning "Open point: perception module status"
    Is the perception module still in use, and should its software be ported to Jazzy?
