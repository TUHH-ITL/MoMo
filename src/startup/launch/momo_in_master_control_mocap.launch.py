import os

from ament_index_python import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node

from base_utils.config.base_launch_config import BaseLaunchConfig
from base_utils.launch.base_launch import generate_base_launch_description
from base_utils.launch.launch_utils import (
    launch_manipulation_node,
    launch_mocap_driver,
    launch_node,
    launch_ps4_joy,
    launch_rviz,
)
from camera_stream_server.camera_stream_server_node_config import (
    CameraStreamServerNodeConfig,
)
from gentle_stop.gentle_stop_node_config import GentleStopNodeConfig
from localization_switcher.localization_switcher_config import (
    LocalizationSwitcherNodeConfig,
)
from master_control.master_control_node_config import MasterControlNodeConfig
from mission_control.features.node_infos import (
    camera_streaming_node_info,
    enable_localization_switch_node_info,
    gentle_stop_node_info,
    localization_watcher_node_info,
    master_control_node_info,
    node_info_db,
    obstacle_approximation_node_info,
    offset_reduction_node_info,
    order_management_node_info,
    qualisys_localization_node_info,
    tag_pose_converter_node_info,
)
from obstacle_approximation.obstacle_approximation_node_config import (
    ObstacleApproximationNodeConfig,
)
from offset_reduction.offset_reduction_node_config import (
    OffsetReductionNodeConfig,
)
from order_management.order_management_node_config import (
    OrderManagementNodeConfig,
)
from qualisys_localization.qualisys_driver_node_config import (
    QualisysDriverNodeConfig,
)
from qualisys_localization.qualisys_localization_node_config import (
    QualisysLocalizationNodeConfig,
)
from tag_position_conversion.tag_position_conversion_node_config import (
    TagPositionConversionNodeConfig,
)
from teleop.teleop_node_config import TeleopNodeConfig


def without_base_nodes(base_launch: LaunchDescription, package_names: set[str]) -> list:
    """Return the base launch entities minus the nodes of the given packages.

    Used to replace base nodes whose configuration MoMo has to customize
    beyond what BaseLaunchConfig exposes, or to drop nodes MoMo does not run.
    """
    return [
        entity
        for entity in base_launch.entities
        if not (isinstance(entity, Node) and entity.node_package in package_names)
    ]


def generate_launch_description():
    var_name = "ROBOT_NAME"
    robot_name = os.getenv(var_name)
    if not robot_name:
        raise RuntimeError(f"Required environment variable {var_name} is not set or empty.")

    cargo_storage_manager_config_path = os.path.join(
        get_package_share_path("startup"),
        "config",
        "cargo_storage_manager.yaml",
    )
    factsheet_file_path = os.path.join(
        get_package_share_path("startup"),
        "config",
        "factsheet.py",
    )
    manipulation_config_path = os.path.join(
        get_package_share_path("manipulation"),
        "config",
        "manipulation.yaml",
    )
    rviz_config = os.path.join(
        get_package_share_path("startup"),
        "rviz",
        "mocap.rviz",
    )
    state_machine_file = os.path.join(
        get_package_share_path("startup"),
        "state_machine_definitions",
        "momo.py",
    )

    mocap_external_pose_topic = "itl_jackal_1/pose"

    base_config = BaseLaunchConfig(
        backend_ip=os.getenv("MASTER_CONTROL_ADDRESS", "134.28.189.159:50051"),
        state_machine_definition=state_machine_file,
        cargo_storage_manager_config_path=cargo_storage_manager_config_path,
        factsheet_file_path=factsheet_file_path,
        map_file="itl_mocap_aligned_new_clean.yaml",
        network_interface="wlo1",
        joystick_device="/dev/input/js0",
        autonomous_control_topic="cmd_vel_smoothed",
    )

    # The base launch starts the teleop node with this config; only the joy
    # driver is launched below (launch_ps4_teleop would start teleop twice).
    teleop_config = TeleopNodeConfig(
        device=base_config.joystick_device,
        twist_output_topic=base_config.teleop_twist_topic,
        status_output_topic=base_config.teleop_status_topic,
        master_control_teleop_cmd_input_topic=base_config.master_control_drive_command_topic,
        motor_command_input_topic=base_config.platform_twist_topic,
        min_message_frequency_in_hz=10,
        joy_index_drive=1,
        joy_index_steer=3,
        joy_index_strafe=0,
        key_index_gear_up=5,
        key_index_gear_down=5,
        key_index_deadman=4,
        key_index_hand_over_control=0,
        key_index_cancel=3,
        key_index_pre_shutdown_1=6,
        key_index_pre_shutdown_2=7,
        key_index_shutdown_1=6,
        key_index_shutdown_2=7,
        max_linear_velocities_in_meters_per_second=[0.30, 0.7, 1.0],
        max_angular_velocities_in_meters_per_second=[0.3, 0.6, 0.8],
    )

    base_launch = generate_base_launch_description(base_config, teleop_config)

    ### BEGIN MoMo overrides of base nodes
    # MoMo is localized by mocap, so the pose comes from qualisys, not AMCL.
    order_management_config = OrderManagementNodeConfig(
        factsheet_file_path=factsheet_file_path,
        battery_input_topic=base_config.battery_status_topic,
        velocity_input_topic=base_config.platform_twist_topic,
        load_status_input_topic=base_config.cargo_status_topic,
        nav_mode_input_topic=base_config.nav_mode_topic,
        teleop_status_input_topic=base_config.teleop_status_topic,
        pose_input_topic=f"/{robot_name}/{robot_name}/pose",
        pose_input_topic_uses_pose_stamped=True,
    )
    master_control_config = MasterControlNodeConfig(
        server_address=base_config.backend_ip,
        logging_whitelist=list(node_info_db.keys()),
        robot_name=robot_name,
        velocity_input_topic=base_config.platform_twist_topic,
        drive_command_output_topic=base_config.master_control_drive_command_topic,
        dns_server_address=base_config.master_control_dns_server_address,
        dns_token=base_config.master_control_dns_token,
    )
    obstacle_approximation_config = ObstacleApproximationNodeConfig(
        obstacle_threshold=99,
        visualize_obstacles=True,
    )
    replaced_base_packages = {
        order_management_node_info.package_name,
        master_control_node_info.package_name,
        obstacle_approximation_node_info.package_name,
        # Not used with mocap localization.
        localization_watcher_node_info.package_name,
    }
    ### END MoMo overrides of base nodes

    camera_stream_config = CameraStreamServerNodeConfig(
        interface_name=base_config.network_interface,
    )
    gentle_stop_config = GentleStopNodeConfig()
    offset_reduction_config = OffsetReductionNodeConfig(
        omnidirectional_instead_of_differential=True,
    )
    qualisys_localization_config = QualisysLocalizationNodeConfig(
        rigid_body_name="MoMo",
        robot_name=robot_name,
        qualisys_localization_input_topic="/mocap/rigid_bodies",
        publish_tf=True,
        parent_tf_frame="odom",
    )
    localization_switcher_config = LocalizationSwitcherNodeConfig(
        external_pose_stamped_input_topic=mocap_external_pose_topic,
    )

    return LaunchDescription(
        [
            *without_base_nodes(base_launch, replaced_base_packages),
            launch_node(
                order_management_node_info,
                order_management_config,
                robot_name,
            ),
            launch_node(
                master_control_node_info,
                master_control_config,
                robot_name,
            ),
            launch_node(
                obstacle_approximation_node_info,
                obstacle_approximation_config,
                robot_name,
            ),
            # Mocap provides the robot pose: map->odom is identity and
            # qualisys_localization publishes odom->base_link.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom",
                namespace=robot_name,
                remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
                arguments=[
                    "--x", "0",
                    "--y", "0",
                    "--z", "0",
                    "--roll", "0",
                    "--pitch", "0",
                    "--yaw", "0",
                    "--frame-id", "map",
                    "--child-frame-id", "odom",
                ],
            ),
            launch_mocap_driver(
                QualisysDriverNodeConfig(),
                namespace="mocap",
            ),
            launch_ps4_joy(teleop_config, robot_name),
            launch_rviz(rviz_config, robot_name),
            launch_manipulation_node(manipulation_config_path, robot_name),
            launch_node(
                camera_streaming_node_info,
                camera_stream_config,
                robot_name,
            ),
            launch_node(
                gentle_stop_node_info,
                gentle_stop_config,
                robot_name,
            ),
            launch_node(
                qualisys_localization_node_info,
                qualisys_localization_config,
                robot_name,
            ),
            launch_node(
                offset_reduction_node_info,
                offset_reduction_config,
                robot_name,
            ),
            launch_node(
                enable_localization_switch_node_info,
                localization_switcher_config,
                robot_name,
            ),
            # Owns convert_box_center_to_stack (node_infos.py) -- only
            # reached by place_object_template.py's apriltag-box-stacking
            # variant, which MoMo's GPD-based pick/place never uses, but
            # check_feature_node_status still requires its node to be
            # alive and reachable or the whole factsheetRequest action
            # (and therefore the GUI's advertised action list) fails once
            # placeObject is in the factsheet (confirmed live, 2026-10-16).
            launch_node(
                tag_pose_converter_node_info,
                TagPositionConversionNodeConfig(),
                robot_name,
            ),
        ]
    )
