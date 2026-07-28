from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(
        get_package_share_directory("jaka_tf_bridge")
    )
    config_file = package_share / "config" / "jaka_tf.yaml"

    return LaunchDescription(
        [
            Node(
                package="jaka_tf_bridge",
                executable="jaka_tf_node",
                name="jaka_tf_bridge",
                output="screen",
                parameters=[str(config_file)],
            )
        ]
    )
