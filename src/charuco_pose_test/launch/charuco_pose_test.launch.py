from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("charuco_pose_test"))
    config = share / "config" / "charuco_pose.yaml"

    return LaunchDescription(
        [
            Node(
                package="charuco_pose_test",
                executable="charuco_pose_node",
                name="charuco_pose_test",
                output="screen",
                parameters=[str(config)],
            )
        ]
    )
