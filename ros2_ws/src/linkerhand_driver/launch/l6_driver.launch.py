"""LinkerHand L6 驱动启动文件（单手）。

示例：
  ros2 launch linkerhand_driver l6_driver.launch.py side:=left interface_name:=can0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("side", default_value="left"),
            DeclareLaunchArgument("interface_name", default_value="can0"),
            DeclareLaunchArgument("interface_type", default_value="socketcan"),
            DeclareLaunchArgument("state_publish_rate", default_value="50.0"),
            DeclareLaunchArgument("force_publish_rate", default_value="20.0"),
            DeclareLaunchArgument("enabled", default_value="true"),
            Node(
                package="linkerhand_driver",
                executable="linkerhand_l6_driver",
                name="linkerhand_l6_driver",
                namespace=[TextSubstitution(text="linkerhand/"), LaunchConfiguration("side")],
                output="screen",
                parameters=[
                    {
                        "side": LaunchConfiguration("side"),
                        "interface_name": LaunchConfiguration("interface_name"),
                        "interface_type": LaunchConfiguration("interface_type"),
                        "state_publish_rate": ParameterValue(
                            LaunchConfiguration("state_publish_rate"), value_type=float
                        ),
                        "force_publish_rate": ParameterValue(
                            LaunchConfiguration("force_publish_rate"), value_type=float
                        ),
                        "enabled": ParameterValue(
                            LaunchConfiguration("enabled"), value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )

