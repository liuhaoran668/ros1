"""启动右手 LinkerHand L6。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_dir = get_package_share_directory("linkerhand_bringup")
    params_file = os.path.join(bringup_dir, "config", "right.yaml")

    return LaunchDescription(
        [
            Node(
                package="linkerhand_driver",
                executable="linkerhand_l6_driver",
                name="linkerhand_l6_driver",
                namespace="linkerhand/right",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )

