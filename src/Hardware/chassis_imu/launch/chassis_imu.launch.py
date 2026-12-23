from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("imu_port", default_value="/dev/imu"),
        Node(
            package="chassis_imu",
            executable="chassis_imu_node",
            parameters=[{"serial_port": LaunchConfiguration("imu_port")}],
            output="screen",
        ),
    ])
