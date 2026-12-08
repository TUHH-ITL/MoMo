import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import GroupAction

REMAPPING = [
    ("/tf", "tf"),
    ("/tf_static", "tf_static"),
    ("/diagnostics", "diagnostics"),
]


def generate_launch_description():
    default_config_path = os.path.join(
        get_package_share_directory("manipulation"), "config", "manipulation.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("config_path", default_value=default_config_path),
            GroupAction(
                [
                    PushRosNamespace(LaunchConfiguration("namespace")),
                    Node(
                        package="manipulation",
                        executable="manipulation",
                        name="manipulation_node",
                        remappings=REMAPPING,
                        parameters=[LaunchConfiguration("config_path")],
                        output="screen",
                    ),
                ]
            ),
        ]
    )
