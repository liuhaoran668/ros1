from glob import glob
import os

from setuptools import setup


package_name = "linkerhand_driver"


setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jason Yip",
    maintainer_email="yezi.2022@outlook.com",
    description="LinkerHand L6 ROS2 driver node (rclpy).",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "linkerhand_l6_driver = linkerhand_driver.linkerhand_l6_driver_node:main",
        ],
    },
)

