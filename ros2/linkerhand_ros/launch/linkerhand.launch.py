from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _create_node(context, *args, **kwargs):  # noqa: ANN001, D401
    side = LaunchConfiguration("side").perform(context)
    namespace = f"linkerhand_{side}"

    return [
        Node(
            package="linkerhand_ros",
            executable="linkerhand_node",
            name="linkerhand_node",
            namespace=namespace,
            output="screen",
            parameters=[
                LaunchConfiguration("config_file"),
                {
                    "side": LaunchConfiguration("side"),
                    "model": LaunchConfiguration("model"),
                    "can_interface": LaunchConfiguration("can_interface"),
                },
            ],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    default_config = PathJoinSubstitution(
        [FindPackageShare("linkerhand_ros"), "config", "default.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("side", default_value="left"),
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument("model", default_value="L6"),
            DeclareLaunchArgument("config_file", default_value=default_config),
            OpaqueFunction(function=_create_node),
        ]
    )
