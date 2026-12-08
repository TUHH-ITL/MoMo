"""Combined hardware bring-up for standalone manipulation feature testing:
xArm6 + MoveIt (real hardware, with gripper), RealSense D435 (tuned
close-range params), the hand-eye static TF connecting the camera into the
arm's TF tree, the GPD grasp-detection server (config path fixed for this
machine), and manipulation_node itself (no /MoMo namespace -- matches the
arm/camera stack, which also runs unnamespaced here).

This is a manual hardware-test convenience, NOT part of any real MoMo
startup flow -- it assumes the cross-workspace sourcing chain
(/opt/ros/jazzy -> xarm_ws -> grasp_ws -> MoMo) is already done in the
shell that launches it, same requirement as manipulation_node standalone.
It does NOT start mission_control -- run one of the
mission_control/state_machine_definitions/test_manipulation_*.py SMDs
separately (unnamespaced, no -r __ns:=/MoMo, to match) to actually trigger a
feature once everything here is up.

Usage:
    source /opt/ros/jazzy/setup.bash
    source ~/xarm_ws/install/setup.bash
    source ~/grasp_ws/install/setup.bash
    source ~/MoMo/install/setup.bash
    ros2 launch manipulation manipulation_hardware_bringup.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from uf_ros_lib.moveit_configs_builder import MoveItConfigsBuilder
from uf_ros_lib.uf_robot_utils import load_yaml


def _launch_tf_namespace_relay(context, *args, **kwargs):
    """Bridges this file's own unnamespaced TF (xArm driver's
    robot_state_publisher, RealSense's camera node -- both default to the
    absolute /tf topic like every other vendor package; there is no
    launch-time override for it, unlike this repo's own first-party nodes
    which explicitly remap ("/tf", "tf") everywhere, e.g.
    manipulation.launch.py's REMAPPING constant) into a namespaced /tf so
    rviz (running under /MoMo per momo_in_master_control_mocap.launch.py,
    itself already correctly remapped) can see the arm/camera TF tree
    alongside the chassis's. Only added when `namespace` is actually set --
    relaying a topic onto itself would self-loop.
    """
    namespace = LaunchConfiguration("namespace").perform(context)
    if not namespace:
        return []

    def _relay(name, topic):
        return Node(
            package="topic_tools",
            executable="relay",
            name=name,
            arguments=[f"/{topic}", f"/{namespace}/{topic}"],
            output="screen",
        )

    return [_relay("tf_namespace_relay", "tf"), _relay("tf_static_namespace_relay", "tf_static")]


def _launch_servo_and_joy(context, *args, **kwargs):
    """manipulator_remote_control's collision-aware Cartesian jog: the
    moveit_servo node (streams to the SAME xarm6_traj_controller our
    already-running move_group uses) plus the joy_node feeding it, reusing
    this arm-test bringup's already-running driver/controller/move_group --
    deliberately NOT xarm_moveit_servo's own
    _robot_moveit_servo(_realmove).launch.py, which launches its own
    separate driver/controller/rviz/joint_state_publisher and would fight
    the ones this file already starts above (same one-driver-connection
    constraint seen live during today's mode-0/mode-1 raw-SDK recovery --
    see momo_manipulation_feature_integration memory). Only dof/robot_type/
    hw_ns/add_gripper affect the actual robot model & planning group used
    below -- kept identical to what xarm6_moveit_realmove.launch.py already
    passes above; everything else is left at MoveItConfigsBuilder's own
    defaults so this doesn't silently diverge from the real running
    move_group's robot_description.
    """
    robot_ip = LaunchConfiguration("robot_ip").perform(context)

    moveit_config = MoveItConfigsBuilder(
        context=context,
        controllers_name="controllers",
        robot_ip=robot_ip,
        dof="6",
        robot_type="xarm",
        hw_ns="xarm",
        add_gripper="true",
    ).to_moveit_configs()

    robot_description_parameters = {}
    robot_description_parameters.update(moveit_config.robot_description)
    robot_description_parameters.update(moveit_config.robot_description_semantic)
    robot_description_parameters.update(moveit_config.robot_description_kinematics)
    robot_description_parameters.update(moveit_config.joint_limits)
    robot_description_parameters.update(moveit_config.planning_pipelines)

    servo_yaml = load_yaml("xarm_moveit_servo", "config/xarm_moveit_servo_config.yaml")
    servo_yaml["move_group_name"] = "xarm6"
    servo_yaml["command_out_topic"] = "/xarm6_traj_controller/joint_trajectory"
    servo_params = {"moveit_servo": servo_yaml}

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        parameters=[servo_params, robot_description_parameters],
        output="screen",
    )

    actions = [servo_node]

    if LaunchConfiguration("standalone_joy").perform(context) == "true":
        # Only for testing the arm with NO base/momo_no_master_control_mocap
        # stack running -- when that full stack is up, its
        # launch_ps4_teleop() (base_utils/launch/launch_utils.py) already
        # owns the pad via joy_control_mode_arbiter (deadman + button 9
        # switches between driving the base and jogging this arm on the
        # SAME physical pad). Running both at once double-publishes
        # /teleop/joy. Launch with standalone_joy:=false in that case.
        actions.append(Node(
            package="joy",
            executable="joy_node",
            name="joy_node",
            parameters=[
                os.path.join(get_package_share_directory("teleop"), "config", "ps4_joy.yaml"),
            ],
            remappings=[("joy", "teleop/joy")],
            output="screen",
        ))

    return actions


def generate_launch_description():
    robot_ip = LaunchConfiguration("robot_ip")
    gpd_config_file = LaunchConfiguration("gpd_config_file")
    no_gui_ctrl = LaunchConfiguration("no_gui_ctrl")

    # Deliberately NOT xarm6_moveit_realmove.launch.py -- that wrapper
    # hardcodes no_gui_ctrl='false' when it includes this same
    # _robot_moveit_realmove.launch.py underneath, so there is no way to
    # suppress rviz2 by passing launch_arguments through it. Calling the
    # inner file directly (with the same robot_ip/dof/robot_type/hw_ns the
    # wrapper would have forwarded) lets no_gui_ctrl actually take effect.
    # Why this matters: rviz2 measured at 280%+ CPU on this machine,
    # alongside servo_node's own continuous ~85-90% real-time thread --
    # together they starved move_group enough to cause live
    # "Timed out waiting for a response" planning failures (confirmed
    # 2026-09-18, load average ~10). no_gui_ctrl defaults to true here;
    # pass no_gui_ctrl:=false if you actually want RViz for this run and
    # can accept the CPU cost.
    xarm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("xarm_moveit_config"),
                "launch",
                "_robot_moveit_realmove.launch.py",
            )
        ),
        launch_arguments={
            "robot_ip": robot_ip,
            "dof": "6",
            "robot_type": "xarm",
            "hw_ns": "xarm",
            "add_gripper": "true",
            "no_gui_ctrl": no_gui_ctrl,
        }.items(),
    )

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py"
            )
        ),
        launch_arguments={
            "enable_depth": "true",
            "enable_color": "true",
            "pointcloud.enable": "true",
            "align_depth.enable": "true",
            # 848x480 is Intel's own documented optimal resolution for
            # DEPTH ACCURACY on D435/D435i (not the highest available --
            # higher resolutions give a visually denser cloud but noisier
            # per-pixel depth on this sensor). Was 1280x720x6 -- see
            # momo_grasp_accuracy_troubleshooting memory for the full
            # tuning history/sourcing. Compare grasp reliability against
            # the higher-resolution baseline before assuming this helped.
            "depth_module.depth_profile": "848x480x6",
            # 848x480 is NOT a valid color-sensor resolution on this D435 at
            # all (confirmed live via `ros2 param describe /camera/camera
            # rgb_camera.color_profile` -- the full supported list is
            # 1280x720x{6,10,15}, 1920x1080x8, 640x480x{6,15,30},
            # 424x240x{6,15,30,60}; no 848x480 entry exists for color,
            # unlike depth). Color resolution doesn't affect point
            # GEOMETRY (depth stream defines that) -- it only affects the
            # colorized cloud's per-point RGB texture, so the real
            # criterion is aspect-ratio match to depth's 848x480 (~16:9)
            # for clean align_depth mapping. 1280x720 is the closest 16:9
            # match available; 15fps keeps decent temporal freshness
            # without 1920x1080x8's low 8fps.
            "rgb_camera.color_profile": "1280x720x15",
            "depth_module.enable_auto_exposure": "false",
            "depth_module.exposure": "8500",
            "spatial_filter.enable": "true",
            "hole_filling_filter.enable": "true",
            "decimation_filter.enable": "false",
            "temporal_filter.enable": "false",
            "pointcloud.allow_no_texture_points": "true",
        }.items(),
    )

    # Hand-eye calibration result: link_eef -> camera_link. Connects the
    # RealSense driver's own TF root into the arm's tree. See
    # momo_xarm6_grasping_setup memory for how these numbers were derived
    # (composed from the raw easy_handeye2 calibration + camera intrinsic
    # offset) -- redo the calibration if the camera is ever remounted.
    handeye_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="handeye_static_transform_publisher",
        arguments=[
            "--x", "0.08691771",
            "--y", "0.026088",
            "--z", "0.02689307",
            "--qx", "0.00560612",
            "--qy", "-0.72105355",
            "--qz", "-0.0043168",
            "--qw", "0.69284321",
            "--frame-id", "link_eef",
            "--child-frame-id", "camera_link",
        ],
        output="screen",
    )

    gpd_server = Node(
        package="gpd_ros2",
        executable="detect_grasps_server",
        name="detect_grasps_server",
        parameters=[{
            "config_file": gpd_config_file,
            "rviz_topic": "grasp_poses",
        }],
        # Known unfixed upstream memory-safety bug (atenpas/gpd_ros#24,
        # "double free or corruption (out)", SIGABRT after a few dozen
        # detect calls in one long-running process) -- these env vars
        # suppress glibc's own corruption-detection abort so the server
        # keeps running instead of crashing. Does not fix the underlying
        # corruption, just stops it from taking the whole node down.
        additional_env={
            "ASAN_OPTIONS": "new_delete_type_mismatch=0:alloc_dealloc_mismatch=0:detect_leaks=0",
            "MALLOC_CHECK_": "0",
            "MALLOC_PERTURB_": "0",
        },
        # The malloc-safety env vars above don't catch every instance of
        # the upstream crash -- auto-restart on death so a live pick loop
        # recovers on its own instead of needing a manual relaunch.
        respawn=True,
        respawn_delay=1.0,
        output="screen",
    )

    # Not exposed as an rs_launch.py argument in this realsense-ros version
    # (checked --show-args -- absent), only as a runtime param after the
    # camera node is already up. "High Accuracy" (3) trades point density
    # for depth accuracy -- tried as a mitigation for scattered/random GPD
    # grasp misses after `remove_outliers=1` alone wasn't fully sufficient.
    # See momo_grasp_accuracy_troubleshooting memory for the full context.
    set_visual_preset = ExecuteProcess(
        cmd=["ros2", "param", "set", "/camera/camera",
             "depth_module.visual_preset", "3"],
        output="screen",
    )

    # The controller resets its configured TCP payload to 0kg on every
    # power cycle (confirmed repeatedly -- see
    # momo_manipulation_feature_integration memory) which reintroduces the
    # C31 "abnormal joint current" nuisance trips this whole project
    # chased for days. Previously reapplied by hand every session via a
    # throwaway SDK C++ program; now done automatically via the driver's
    # own /xarm/set_tcp_load ROS service (gated by `services.set_tcp_load`
    # in xarm_params.yaml -- was false, now enabled). Weight/CoG match
    # what's been applied by hand all along: 3.0kg (raised from an initial
    # 0.75kg gripper-only estimate, per explicit user request, to tolerate
    # heavier real objects -- deliberately trades some collision-detection
    # sensitivity for payload headroom), CoG at the flange origin (0,0,0 --
    # not the gripper's own offset center, chosen to sidestep a suspicious
    # 1000x scaling anomaly seen once with a nonzero CoG value, never fully
    # explained).
    set_tcp_load = ExecuteProcess(
        cmd=["ros2", "service", "call", "/xarm/set_tcp_load",
             "xarm_msgs/srv/SetTcpLoad",
             "{weight: 3.0, center_of_gravity: [0.0, 0.0, 0.0]}"],
        output="screen",
    )

    manipulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("manipulation"), "launch", "manipulation.launch.py"
            )
        ),
        # namespace left at its default ("") deliberately -- must match the
        # arm/camera stack above, which is also unnamespaced here. Only
        # actually included below when `namespace` (this file's own arg,
        # default "") is unset -- when running alongside
        # momo_in_master_control_mocap.launch.py (namespace:=MoMo), THAT
        # launch already starts its own manipulation_node under /MoMo;
        # starting a second one here would double-activate every feature.
    )

    def _launch_manipulation_if_standalone(context, *args, **kwargs):
        if LaunchConfiguration("namespace").perform(context):
            return []
        return [manipulation_launch]

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value="192.168.1.202"),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description=(
                    "Set to MoMo (matching robot_name elsewhere) when running "
                    "this alongside momo_in_master_control_mocap.launch.py, so "
                    "the arm/camera TF gets relayed into /MoMo/tf for rviz and "
                    "manipulation_node isn't started twice. Leave empty for "
                    "standalone hardware testing (this file's normal use)."
                ),
            ),
            DeclareLaunchArgument(
                "no_gui_ctrl",
                default_value="true",
                description=(
                    "Suppress rviz2 (measured 280%+ CPU on this machine, "
                    "contributing to live move_group response timeouts alongside "
                    "servo_node's own continuous load). Pass no_gui_ctrl:=false "
                    "if you need RViz for this run."
                ),
            ),
            DeclareLaunchArgument(
                "standalone_joy",
                default_value="true",
                description=(
                    "Start this launch's own joy_node for manipulator_remote_control. "
                    "Set false when the full base stack (momo_no_master_control_mocap.launch.py) "
                    "is also running -- its launch_ps4_teleop() already routes the pad to "
                    "this arm via joy_control_mode_arbiter, and a second joy_node here would "
                    "double-publish /teleop/joy."
                ),
            ),
            DeclareLaunchArgument(
                "gpd_config_file",
                default_value=os.path.expanduser(
                    "~/grasp_ws/src/grasp_detection_ros2/gpd_ros2/config/ros_eigen_params.cfg"
                ),
            ),
            xarm_launch,
            realsense_launch,
            handeye_static_tf,
            gpd_server,
            # arm/controller take a moment to activate (same
            # ros2_control-must-finish-first race seen with home_arm --
            # give it a head start before building the servo_node's
            # MoveItConfigsBuilder config and starting the joy pipeline).
            TimerAction(period=5.0, actions=[OpaqueFunction(function=_launch_servo_and_joy)]),
            # give the camera node time to be up and its param server ready
            # before trying to set the runtime-only visual_preset param.
            TimerAction(period=5.0, actions=[set_visual_preset]),
            OpaqueFunction(function=_launch_tf_namespace_relay),
            # give the xarm driver time to finish its hardware init (report
            # connection, controller activation) before calling its
            # service -- matches the same rough timing the driver itself
            # takes to log "System Sucessfully configured!" on a normal
            # boot. Best-effort: if the arm still has a residual fault at
            # this exact moment, the call can silently no-op (same
            # underlying risk as running it by hand) -- check tcp_load if
            # picks start faulting again despite this.
            TimerAction(period=5.0, actions=[set_tcp_load]),
            # manipulation_node needs the arm/MoveIt/gripper action servers
            # and GPD's service already up -- give the rest of the stack a
            # head start rather than racing it. Skipped when namespace is
            # set -- see _launch_manipulation_if_standalone above.
            TimerAction(period=8.0, actions=[OpaqueFunction(function=_launch_manipulation_if_standalone)]),
        ]
    )
