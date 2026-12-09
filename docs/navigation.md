# Localization, Navigation and Mapping

MoMo currently localizes with a Qualisys motion capture system and navigates with Nav2. The configuration is in the `momo_navigation` package.

## Localization with Motion Capture

Reflective markers on MoMo are tracked by the Qualisys system as a rigid body named `MoMo`. Two nodes turn this into a robot pose:

1. **`qualisys_driver_node`** (namespace `/mocap`, from `mocap4ros2_qualisys`) connects to Qualisys Track Manager and publishes all rigid bodies on `/mocap/rigid_bodies`.
2. **`qualisys_localization_node`** (namespace `/MoMo`, from `robotics_base`) picks the rigid body named `MoMo` and publishes:
    - `/MoMo/MoMo/pose` (`geometry_msgs/PoseStamped`)
    - `/MoMo/MoMo/odometry` (`nav_msgs/Odometry`)
    - the `odom → base_link` transform

A static identity transform `map → odom` is published as well, so `map`, `odom` and the motion capture origin are the same frame.

The wheel odometry from `mecanum_wheel_odometry` is still published on `odometry/wheel`, but it does **not** publish a transform by default (`publish_tf: false` in `controller.yaml`), because `base_link` can only have one parent in the TF tree.

!!! note "Rigid body name"
    The name in Qualisys Track Manager must match `rigid_body_name` exactly (case-sensitive). It is set in `momo_no_master_control_mocap.launch.py` and `momo_in_master_control_mocap.launch.py`.

!!! warning "Open point: localization without motion capture"
    The previous AMCL/EKF setup was removed in favor of motion capture. Is there a plan to document localization outside the motion capture lab?

## Navigation

`momo_navigation.launch.py` starts Nav2 with `config/nav2_params_mocap.yaml`. It is started by `momo_no_master_control_mocap.launch.py`.

| Part | Configuration |
|---|---|
| Controller | `RotationShimController` with MPPI (`Omni` motion model). It first turns towards the path, then MPPI uses the mecanum wheels to drive in any direction. |
| Planner | `NavfnPlanner` |
| Smoother | `SimpleSmoother` |
| Footprint | 0.76 m × 0.64 m |
| Obstacle sensors | None at the moment (see below) |

!!! warning "Open point: lidars in the costmaps"
    `observation_sources` is not set in either costmap in `nav2_params_mocap.yaml`, with the comment that both lidars are disconnected. The lidars are connected now, so Nav2 does not avoid obstacles it sees with them. Add `scan_1` and `scan_2` as observation sources, then update this page.

Nav2 sends its velocity commands on `cmd_vel_nav2`. Mission control decides whether they or the joystick commands reach the drive controller.

## Map

The map server loads the map given by `map_file` in `momo_no_master_control_mocap.launch.py`.

!!! warning "Open point: which map is used"
    The launch file currently loads `itl_mocap_aligned_new_clean.yaml` from `map_handling` (in `robotics_base`), while the maps recorded with the new SLAM setup are in `momo_navigation/maps` (`lab_mocap.yaml`, `lab_mocap_v2.yaml`). Decide which one is the default.

## Create a New Map

`slam_mapping.launch.py` builds an occupancy grid map in motion capture coordinates with `slam_toolbox`. Scan matching and loop closure are switched off: every scan is inserted exactly at the motion capture pose. The resulting map therefore lines up with the motion capture origin, no matter where mapping started.

1. Make sure the robot stack with motion capture is running (`momo-mocap-control.service`).
2. Start mapping:

    ```bash
    ros2 launch momo_navigation slam_mapping.launch.py
    ```

3. Drive MoMo around the area with the joystick. Watch the map in RViz on `/MoMo/slam_map`.
4. Save the map:

    ```bash
    ros2 run nav2_map_server map_saver_cli -f <name> -t /MoMo/slam_map
    ```

The mapping uses the front lidar (`/MoMo/scan_2`). When the motion capture system loses the robot, the last good pose is kept, so no scans are added until tracking resumes.

!!! warning "Open point: screenshot"
    Add a screenshot of RViz during mapping and of a finished map.
