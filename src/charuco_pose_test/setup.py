from glob import glob
import os

from setuptools import find_packages, setup

package_name = "charuco_pose_test"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py"),
        ),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wangtao",
    maintainer_email="3241010023@qq.com",
    description="ROS 2 ChArUco board pose and TF test node",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "charuco_pose_node = "
            "charuco_pose_test.charuco_pose_node:main",
        ],
    },
)
