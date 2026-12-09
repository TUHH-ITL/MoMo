# API Reference

This section describes the nodes, parameters and topics of MoMo's own packages. Topic names are relative: with the default startup they are inside the `/MoMo` namespace (for example `motors_ready` becomes `/MoMo/motors_ready`).

## mecanum_maxon_control

This package drives the four mecanum wheels through the Maxon EPOS4 drives and `ros2_canopen`. It is started by `mecanum_drive.launch.py`, which is included in `start_up.launch.py`.

The wheels and CANopen nodes are mapped like this:

| CANopen node | Device name | Wheel |
|---|---|---|
| 1 | `cia402_device_1` | front left |
| 2 | `cia402_device_2` | front right |
| 3 | `cia402_device_3` | rear left |
| 4 | `cia402_device_4` | rear right |

The bus configuration and the EPOS4 parameter files (DCF) are in `config/maxon_mecanum_bus`.

### mecanum_epos4_controller

Converts velocity commands into wheel speeds using mecanum kinematics and sends them to the four drives as profile velocity targets. At startup it resets, configures and enables all four drives. When they are ready, it logs `All four EPOS4 drives initialized in profile velocity mode` and publishes `motors_ready`.

The controller keeps the last command until a new one arrives (`command_timeout: 0.0`). The joystick and Nav2 send a zero command when they stop.

**Subscribed topics**

- `cmd_vel_switched` (`geometry_msgs/TwistStamped`): velocity command, selected by mission control from joystick, Nav2 and safety stop.

**Published topics** (all latched)

- `motors_ready` (`std_msgs/Bool`): all four drives are initialized.
- `motors_failed` (`std_msgs/Bool`): the drives could not be initialized.
- `drives_unpowered` (`std_msgs/Bool`): the drives stopped accepting commands, for example after the emergency stop cut their power.

**Parameters** (`config/controller.yaml`)

| Parameter | Value | Description |
|---|---|---|
| `wheel_radius` | 0.10 | Wheel radius in m |
| `wheelbase` | 0.54 | Distance between front and rear axle in m |
| `track_width` | 0.58 | Distance between left and right wheels in m |
| `gear_ratio` | 21.0 | Motor revolutions per wheel revolution |
| `motor_directions` | `[1, 1, 1, 1]` | Sign of each motor command (front left, front right, rear left, rear right) |
| `max_motor_rpm` | 3000 | Motor speed limit (about 1.5 m/s). Must stay below 3170, the maximum profile velocity in the DCF files |
| `max_linear_velocity` | 4.0 | Limit for the linear command in m/s |
| `max_angular_velocity` | 3.0 | Limit for the angular command in rad/s |
| `max_wheel_acceleration` | 1050 | Acceleration limit in motor rad/s² (about 10000 motor RPM/s, 0.3 s from standstill to full speed) |
| `max_wheel_deceleration` | 1050 | Deceleration limit in motor rad/s² |
| `command_timeout` | 0.0 | Stop if no command arrives for this many seconds (0 = keep the last command) |
| `publish_rate` | 50 | Control loop rate in Hz |
| `auto_start` | true | Initialize the drives at startup |
| `startup_settle_delay` | 30 | Seconds to wait for the CANopen bus before initializing the drives |
| `startup_retries` | 40 | Attempts to initialize each drive |
| `startup_retry_delay` | 3.0 | Seconds between attempts |
| `startup_drive_stagger` | 2.0 | Seconds between initializing one drive and the next |
| `direct_can_velocity` | true | Send velocity targets directly as CAN frames |
| `can_interface` | `can0` | CAN interface for direct velocity frames |
| `cmd_vel_topic` | `cmd_vel_switched` | Topic for velocity commands |
| `unpowered_threshold` | 20 | Failed sends in a row before `drives_unpowered` is reported |

### mecanum_wheel_odometry

Calculates the robot's motion from the wheel encoders (dead reckoning).

**Subscribed topics**

- `/cia402_device_{1..4}/joint_states` (`sensor_msgs/JointState`): wheel velocities from the drives.

**Published topics**

- `odometry/wheel` (`nav_msgs/Odometry`): wheel odometry.
- `tf`: `odom → base_link`, only if `publish_tf` is true.

**Parameters**

It reads the same geometry parameters as the controller, plus:

| Parameter | Default | Description |
|---|---|---|
| `odom_topic` | `odometry/wheel` | Output topic |
| `odom_frame_id` | `odom` | Odometry frame |
| `base_frame_id` | `base_link` | Robot frame |
| `publish_tf` | false | Publish `odom → base_link`. Keep it off when motion capture localization is running, because it publishes the same transform |
| `pose_covariance_diagonal` | `[0.01, 0.01, 0, 0, 0, 0.02]` | Pose covariance |
| `twist_covariance_diagonal` | `[0.01, 0.01, 0, 0, 0, 0.02]` | Twist covariance |

### arduino_status_indicator

Sends the robot state to the Arduino that controls the LEDs and speaker. See [LED Status](3_startup_procedure.md#led-status) for the colors.

**Subscribed topics**

- `motors_ready`, `motors_failed`, `drives_unpowered` (`std_msgs/Bool`): from the controller.
- `mission_control/state_change`: active mission control features.
- `/manipulation/pick_status` (`std_msgs/String`): state of the manipulation module.

**Parameters**

| Parameter | Default | Description |
|---|---|---|
| `connected_port` | `/dev/ttyArduinoStatus` | Serial port of the Arduino. Set with the `status_indicator_port` launch argument |
| `baudrate` | 9600 | Serial baud rate |

### Launch arguments of `mecanum_drive.launch.py`

| Argument | Default | Description |
|---|---|---|
| `can_interface` | `can0` | CAN interface |
| `odometry_delay` | 3.0 | Seconds before the wheel odometry starts |
| `status_indicator_port` | `/dev/ttyArduinoStatus` | Serial port of the status Arduino |

## Lidars

Both SICK TiM5xx lidars are started by `startup/launch/tim_lidars.launch.py` with `sick_scan_xd`.

| Lidar | Frame | Topics | Mounting |
|---|---|---|---|
| TiM 1 (rear, faces backwards) | `tim_1` | `scan_1`, `cloud_1` | x −0.359 m, y 0.178 m, z 0.27 m |
| TiM 2 (front) | `tim_2` | `scan_2`, `cloud_2` | x 0.440 m, y −0.202 m, z 0.285 m, yaw −2.06° (calibrated with motion capture) |

The angle ranges are cropped to remove the parts of each scan that hit the robot itself.

## Motion Capture Localization

See [Localization, Navigation and Mapping](navigation.md#localization-with-motion-capture).

**Published topics** (`qualisys_localization_node`)

- `MoMo/pose` (`geometry_msgs/PoseStamped`): robot pose, `/MoMo/MoMo/pose` with the default namespace.
- `MoMo/odometry` (`nav_msgs/Odometry`): robot pose and velocity, `/MoMo/MoMo/odometry`.
- `tf`: `odom → base_link`.
