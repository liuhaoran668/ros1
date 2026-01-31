from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = "linkerhand_ros"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jason Yip",
    maintainer_email="yezi.2022@outlook.com",
    description="ROS2 node wrapper for Linkerhand Python SDK.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "linkerhand_node = linkerhand_ros.linkerhand_node:main",
        ],
    },
)
