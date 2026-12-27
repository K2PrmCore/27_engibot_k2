import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("vision"), "config", "vision.yaml"
    )
    return LaunchDescription([
        Node(
            package="vision",
            executable="vision_node",
            name="vision_node",
            parameters=[config],
            output="screen",
        )
    ])
