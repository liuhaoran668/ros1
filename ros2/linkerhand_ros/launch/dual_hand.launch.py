from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_config = PathJoinSubstitution(
        [FindPackageShare("linkerhand_ros"), "config", "default.yaml"]
    )

    left_node = Node(
        package="linkerhand_ros",
        executable="linkerhand_node",
        name="linkerhand_node",
        namespace="linkerhand_left",
        output="screen",
        parameters=[
            default_config,
            {
                "side": "left",
                "model": "L6",
                "can_interface": LaunchConfiguration("left_can_interface"),
            },
        ],
    )

    right_node = Node(
        package="linkerhand_ros",
        executable="linkerhand_node",
        name="linkerhand_node",
        namespace="linkerhand_right",
        output="screen",
        parameters=[
            default_config,
            {
                "side": "right",
                "model": "L6",
                "can_interface": LaunchConfiguration("right_can_interface"),
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("left_can_interface", default_value="can0"),
            DeclareLaunchArgument("right_can_interface", default_value="can1"),
            left_node,
            right_node,
        ]
    )
