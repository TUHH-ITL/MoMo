# Installation

This section guides you through installing the software needed to run MoMo. Everything runs on the robot's onboard computer (the **Main PC**) with ROS 2 Jazzy.

![Software structure](assets/software-structure.png)

!!! warning "Open point: new software structure image"
    The image above still shows the old two-computer setup with the Control PC and `ros1_bridge`. It needs to be replaced with a diagram of the single-PC Jazzy stack.

## Overview

The Maxon EPOS4 motor drives are controlled directly from ROS 2 over CAN with [`ros2_canopen`](https://github.com/ros-industrial/ros2_canopen). The previous setup needed a second computer (Intel NUC) running ROS 1 Noetic and a `ros1_bridge`. That is no longer necessary.

| Component | Version |
|---|---|
| Operating system | Ubuntu 24.04 LTS |
| ROS | ROS 2 Jazzy |
| DDS middleware | Fast DDS (`rmw_fastrtps_cpp`) |
| CAN interface | Kvaser Leaf Light HS v2 (SocketCAN, `kvaser_usb` kernel driver) |

The workspace contains these packages:

| Package | Purpose |
|---|---|
| `mecanum_maxon_control` | Converts `cmd_vel` into wheel velocities for the four EPOS4 drives, wheel odometry, LED and speaker status |
| `ros2_canopen` | CANopen master and CiA 402 drivers (included in the workspace, with a small build change) |
| `momo_description` | URDF model and `robot_state_publisher` |
| `momo_navigation` | Nav2 and slam_toolbox configuration and maps |
| `startup` | Launch files that start the whole robot, systemd services |
| `arduino` | Firmware for the Arduino that controls LEDs and speaker |
| `sick_scan_xd` | Driver for the two SICK TiM5xx lidars (submodule) |
| `mocap4ros2_qualisys` | Driver for the Qualisys motion capture system (submodule) |
| `robotics_base` | Mission control, teleoperation, localization and manipulation nodes shared with other ITL robots (submodule) |

!!! warning "Open point: robotics_base access"
    The `robotics_base` submodule points to the TUHH GitLab (`collaborating.tuhh.de`), which is not publicly accessible. External users cannot clone it. Decide whether to publish it, mirror the required packages, or document which features are unavailable without it.

## Install Ubuntu and ROS 2

1. Install [Ubuntu 24.04 LTS](https://ubuntu.com/download/desktop) on the Main PC.
2. Install ROS 2 Jazzy following the [official instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) (`ros-jazzy-desktop`).
3. Install the development tools:

    ```bash
    sudo apt install python3-colcon-common-extensions python3-rosdep python3-vcstool
    sudo rosdep init
    rosdep update
    ```

!!! warning "Open point: ROS installation on the robot"
    The MoMo PC has both `/opt/ros/jazzy` (apt) and a source build in `~/ros2_jazzy`. The systemd services source `/opt/ros/jazzy`. Confirm that the apt installation is sufficient so the docs can recommend only that.

Do **not** source any other ROS distribution in the same shell. Mixing distributions (for example a leftover `/opt/ros/humble`) breaks the Python C extensions of `rclpy`.

## Clone the Repository

Clone the `jazzy` branch together with its submodules:

```bash
cd ~
git clone -b jazzy --recurse-submodules https://github.com/TUHH-ITL/MoMo.git
cd MoMo
```

The repository is itself the colcon workspace: packages are in `MoMo/src`, and the build creates `MoMo/build` and `MoMo/install`.

## Install Dependencies

```bash
cd ~/MoMo
sudo apt update
sudo apt install -y libtool libtool-bin libboost-all-dev \
  ros-jazzy-diagnostic-updater ros-jazzy-joy ros-jazzy-teleop-twist-joy \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
rosdep install --from-paths src --ignore-src -r -y
```

## Build the Workspace

```bash
cd ~/MoMo
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Always source `/opt/ros/jazzy/setup.bash` before building. Otherwise CMake cannot find system packages such as `diagnostic_updater`.

## Set Up the CAN Interface

The EPOS4 drives are connected to the PC through the Kvaser USB CAN adapter. The bus runs at 1 Mbit/s.

A systemd service brings `can0` up automatically every time the adapter appears, at boot and when it is plugged in again. Install it once:

```bash
cd ~/MoMo/src/mecanum_maxon_control
sudo cp systemd/can0-up.service /etc/systemd/system/can0-up.service
sudo systemctl daemon-reload
sudo systemctl enable --now can0-up.service
```

Check that it worked:

```bash
ip -details -statistics link show can0
```

The output must show `can0` as `UP` with `bitrate 1000000`. If `can0` does not exist, check that the adapter is connected (`lsusb | grep -i kvaser`) and load the driver with `sudo modprobe kvaser_usb`.

## Allow CAN Access Without Root

The CANopen master (`device_container_node`) needs raw socket access to `can0`. Instead of running the whole stack as root, the binary gets the `cap_net_raw` and `cap_net_admin` capabilities.

!!! note "Why not run as root?"
    Fast DDS uses shared memory segments per user. Nodes started as root and `ros2` tools started as a normal user cannot see each other, even though they run on the same machine.

The build sets the capabilities automatically after every build of `canopen_core` (`canopen_core/scripts/set_can_capabilities.sh`). For this to work without a password prompt, add a sudoers rule once:

```bash
cd ~/MoMo
echo "$USER ALL=(root) NOPASSWD: /usr/sbin/setcap cap_net_admin,cap_net_raw+ep $(pwd)/install/canopen_core/lib/canopen_core/device_container_node" \
  | sudo EDITOR='tee -a' visudo -f /etc/sudoers.d/momo-can-capabilities
sudo visudo -c
```

`visudo -c` must report `parsed OK`. If it does not, delete `/etc/sudoers.d/momo-can-capabilities` before doing anything else, because a broken sudoers file can lock you out of `sudo`.

Rebuild `canopen_core` and check that the capabilities are set:

```bash
colcon build --symlink-install --packages-select canopen_core
getcap install/canopen_core/lib/canopen_core/device_container_node
```

A binary with capabilities ignores `LD_LIBRARY_PATH`, so it cannot find the workspace libraries on its own. Register the library folders with `ldconfig`:

```bash
find ~/MoMo/install -mindepth 2 -maxdepth 2 -type d -name lib | sort \
  | sudo tee /etc/ld.so.conf.d/momo-ros2.conf
sudo ldconfig
```

Run this again whenever a **new** package is added to the workspace.

## Network Setup

The two SICK TiM5xx lidars are connected over Ethernet. Each lidar must be on its own subnet. If two interfaces share a subnet, Linux cannot decide which one to use.

| Device | Lidar IP | PC interface | PC IP |
|---|---|---|---|
| TiM 1 (rear) | `192.168.1.17` | onboard Ethernet | `192.168.1.40/24` |
| TiM 2 (front) | `192.168.137.247` | USB Ethernet adapter | `192.168.137.43/24` |

The motion capture system (Qualisys) is reached over Wi-Fi. Its address is set in `QualisysDriverNodeConfig` in `robotics_base`.

!!! warning "Open point: network details"
    Confirm the IP plan above, which interface each lidar uses and which addresses should be documented publicly. The second onboard Ethernet port (`192.168.1.41/24`) is in the same subnet as the first one, which should be avoided.

## Arduino (LEDs and Speaker)

The Arduino in the base controls the LED strips and the speaker. Upload `src/arduino/main/main.ino` with the Arduino IDE. See [Electronics](1_assembly_instructions.md#electronics).

The ROS node `arduino_status_indicator` talks to it over USB serial on `/dev/ttyArduinoStatus`.

!!! warning "Open point: udev rule for the Arduino"
    There is no udev rule yet that creates `/dev/ttyArduinoStatus`. Until one exists, the port has to be passed with the `status_indicator_port` launch argument.

## Joystick

MoMo is driven with a gamepad connected to the Main PC through USB.

!!! warning "Open point: which gamepad"
    The `mecanum_maxon_control` README describes a Logitech F710 (`mecanum_teleop.launch.py`), while the full robot stack uses the PS4 teleoperation from `robotics_base`. Decide which one to document.

## Install the Startup Services

Two systemd services start MoMo automatically at boot. They are in `src/startup/systemd`:

| Service | Starts |
|---|---|
| `momo-startup.service` | Robot description, CANopen and motor control, wheel odometry, LED status, lidars (`start_up.launch.py`) |
| `momo-mocap-control.service` | Motion capture localization, Nav2, mission control, teleoperation (`momo_no_master_control_mocap.launch.py`) |

Adjust `User`, `Group` and the paths in both files if your user or workspace location differ, then install them:

```bash
cd ~/MoMo/src/startup/systemd
sudo cp momo-startup.service momo-mocap-control.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable momo-startup.service momo-mocap-control.service
```

See [Startup Procedure](3_startup_procedure.md) for how they work together.

## Building the Documentation Locally (for developers only)

The documentation is built with [MkDocs](https://www.mkdocs.org/).

```bash
pip install mkdocs mkdocs-material mkdocs-material-extensions pillow cairosvg
```

Run this in the folder that contains `mkdocs.yml`:

```bash
mkdocs serve
```
