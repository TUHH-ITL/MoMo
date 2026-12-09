# Startup Procedure

Before continuing, make sure everything is installed as described in [Installation](2_software_setup.md).

## Power On

Press the main power button. The Main PC boots and starts MoMo on its own. You do not need to log in or type any commands.

## What Happens at Boot

Three systemd services start one after another:

1. **`can0-up.service`** brings up the CAN interface at 1 Mbit/s as soon as the Kvaser adapter is detected.
2. **`momo-startup.service`** starts 10 seconds after the network is up. It launches `start_up.launch.py`:
    - robot description (`robot_state_publisher`)
    - CANopen master and the four EPOS4 drives
    - mecanum drive controller and wheel odometry
    - LED and speaker status (`arduino_status_indicator`)
    - both TiM5xx lidars
3. **`momo-mocap-control.service`** starts 45 seconds after `momo-startup`. It launches `momo_no_master_control_mocap.launch.py`:
    - Qualisys motion capture driver and localization
    - map server and Nav2
    - mission control with its state machine
    - teleoperation

The motor drives need some time: the controller waits 30 seconds for the CANopen bus to settle and then initializes the drives. Once all four drives are ready, the speaker says *"Ich bin bereit"* ("I am ready") and the LEDs change from white to the current state.

All nodes run in the `/MoMo` namespace (set by `ROBOT_NAME`).

## LED Status

The LED strips show what MoMo is doing:

| LEDs | Meaning |
|---|---|
| White | Powered on, nothing reported yet |
| Pulsing | Motor drives are booting |
| Green (solid) | Drives ready, or driving a mission |
| Yellow | Idle, paused or waiting |
| Blue | Base is under joystick control |
| Red (solid) | Safety stop (gentle stop) or drives lost power |
| Red-orange | Motor drives failed to start |
| Red | Shutdown or emergency stop (hardware) |
| Orange | Battery warning (hardware) |

With the [manipulation module](5_top_modules.md#manipulation-module):

| LEDs | Meaning |
|---|---|
| Pulsing purple | Arm is looking for a grasp |
| Chasing yellow | Arm is approaching and grasping |
| Flashing green | Grasp succeeded |
| Flashing red | Grasp failed |
| Cyan | Arm is under joystick control |

The hardware states (shutdown, emergency stop, battery warning) are detected by the Arduino directly and always take priority over the states sent by ROS.

!!! warning "Open point: check LED colors"
    Compare this table with the real robot, especially the color of the pulsing boot animation.

## Drive with the Joystick

Hold the enable (deadman) button and use the sticks:

- Left stick up/down: forward and backward
- Left stick left/right: sideways (strafing)
- Right stick left/right: rotate

Releasing the enable button stops the robot.

!!! warning "Open point: button layout"
    Confirm the gamepad and button layout (see the open point in [Installation](2_software_setup.md#joystick)). With the manipulation module, a button switches the joystick between base and arm.

## Check the Status

```bash
systemctl status momo-startup.service momo-mocap-control.service
journalctl -u momo-startup.service -f
journalctl -u momo-mocap-control.service -f
```

To use `ros2` command line tools, use the same settings as the services:

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source /opt/ros/jazzy/setup.bash
source ~/MoMo/install/setup.bash
ros2 node list
```

## Visualize in RViz

The services run without a display, so RViz is not started. Connect to the PC (for example over remote desktop) and run:

```bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix startup)/share/startup/rviz/mocap.rviz
```

## Restart or Stop

Restart everything (stopping `momo-startup` also stops `momo-mocap-control`):

```bash
sudo systemctl restart momo-startup.service momo-mocap-control.service
```

Stop only the control stack, for example to run a different state machine. The motors and lidars keep running:

```bash
sudo systemctl stop momo-mocap-control.service
```

If any node crashes, the whole launch shuts down and systemd restarts it after 5 seconds.

## Start Manually

To work on the robot without the services, stop them and start the launch files yourself:

```bash
sudo systemctl stop momo-startup.service
ros2 launch startup start_up.launch.py
# in a second terminal, once the drives are ready:
ros2 launch startup momo_no_master_control_mocap.launch.py
```

To drive only the base without the rest of the stack:

```bash
ros2 launch mecanum_maxon_control mecanum_drive.launch.py
```

Wait for `All four EPOS4 drives initialized in profile velocity mode` before sending commands.

## Shutdown

Shut down the Main PC normally (`sudo shutdown now`), then switch off the main power.

!!! warning "Open point: shutdown procedure"
    The old `sleepmomo` alias is gone. The teleoperation config has shutdown buttons (`key_index_shutdown_*`). Document the intended way to shut down.
