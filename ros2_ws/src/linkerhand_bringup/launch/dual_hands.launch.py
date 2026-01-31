"""同时启动左右手 LinkerHand L6。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_dir = get_package_share_directory("linkerhand_bringup")
    left_params = os.path.join(bringup_dir, "config", "left.yaml")
    right_params = os.path.join(bringup_dir, "config", "right.yaml")

    return LaunchDescription(
        [
            Node(
                package="linkerhand_driver",
                executable="linkerhand_l6_driver",
                name="linkerhand_l6_driver_left",
                namespace="linkerhand/left",
                output="screen",
                parameters=[left_params],
            ),
            Node(
                package="linkerhand_driver",
                executable="linkerhand_l6_driver",
                name="linkerhand_l6_driver_right",
                namespace="linkerhand/right",
                output="screen",
                parameters=[right_params],
            ),
        ]
    )

