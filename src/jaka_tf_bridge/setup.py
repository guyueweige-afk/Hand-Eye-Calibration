from glob import glob
import os

from setuptools import find_packages, setup


package_name = "jaka_tf_bridge"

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
    description=(
        "Read JAKA TCP pose data and publish base-to-flange ROS 2 TF."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "jaka_tf_node = jaka_tf_bridge.jaka_tf_node:main",
        ],
    },
)
