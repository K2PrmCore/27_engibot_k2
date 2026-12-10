from math import isfinite
from pathlib import Path
from shlex import quote

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def robot(context):
    bringup = Path(get_package_share_directory("engibot_robot_bringup_reference"))
    description = Path(get_package_share_directory("engibot_robot_description_reference"))
    variant = LaunchConfiguration("variant").perform(context)
    if variant == "gazebo":
        if LaunchConfiguration("use_yesense").perform(context) == "true" or any(
            LaunchConfiguration(arg).perform(context)
            for arg in ("hardware_profile", "can_fd", "imu_device")
        ):
            raise ValueError("Gazebo uses its own IMU and has no CAN or hardware profile")
        try:
            gazebo = Path(get_package_share_directory("engibot_gazebo_reference"))
        except PackageNotFoundError as error:
            raise RuntimeError("Stage the optional --with-gazebo package; see GAZEBO.md") from error
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / "launch/gazebo.launch.py")),
            launch_arguments={name: LaunchConfiguration(name) for name in
                              ("headless", "use_et08", "et08_device", "operator_profile")}.items())]
    mock = variant == "mock"
    use_et08 = LaunchConfiguration("use_et08").perform(context) == "true"
    use_imu = LaunchConfiguration("use_yesense").perform(context) == "true"
    serial_device = LaunchConfiguration("et08_device").perform(context)
    hardware_profile = LaunchConfiguration("hardware_profile").perform(context)
    can_fd = LaunchConfiguration("can_fd").perform(context)
    if mock:
        profile = bringup / "config/mock.yaml"
        timeout_ms = 0.0
        if use_imu:
            raise ValueError("Mock uses synthetic yaw; leave use_yesense false")
    else:
        if not hardware_profile or can_fd not in {"0", "1"}:
            raise ValueError("Hardware needs an explicit profile and can_fd=0 or 1")
        profile = Path(hardware_profile).expanduser().resolve()
        data = yaml.safe_load(profile.read_text(encoding="utf-8"))
        parameters = data["engibot_robot_reference"]["ros__parameters"]
        if parameters.get("mock") is not False:
            raise ValueError("Hardware profile must explicitly set mock: false")
        for key in ("feedback_timeout_s", "max_period_s"):
            value = parameters.get(key)
            if not isinstance(value, (float, int)) or isinstance(value, bool) or not isfinite(value) or not value > 0:
                raise ValueError(f"Hardware profile requires positive {key}")
        timeout_ms = parameters["feedback_timeout_s"] * 1000.0
        if not isfinite(timeout_ms):
            raise ValueError("Invalid feedback_timeout_s for the Hardware guard")

    if use_et08 and not serial_device:
        raise ValueError("ET08 input requires an explicit receiver serial device")
    operator_arg = LaunchConfiguration("operator_profile").perform(context)
    operator_profile = Path(operator_arg).expanduser().resolve() if operator_arg else bringup / "config/operator.yaml"
    robot_description = {"robot_description": ParameterValue(Command([
        "xacro ", quote(str(description / "urdf/engibot_robot.urdf.xacro")),
        " use_mock:=", "true" if mock else "false",
        " can_fd:=", can_fd if not mock else "0",
        " feedback_timeout_ms:=", str(timeout_ms),
    ]), value_type=str)}

    # Parameter ownership stays at launch, actuation ownership stays in the controller.
    actions = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description], output="screen"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[str(bringup / "config/manager.yaml")],
             remappings=[("~/robot_description", "/robot_description")], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "-c", "/controller_manager"], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["engibot_robot_reference", "-c", "/controller_manager", "--inactive",
                        "--param-file", str(description / "config/geometry.generated.yaml"),
                        "--param-file", str(profile)], output="screen"),
        Node(package="engibot_operator_reference", executable="et08_operator",
             parameters=[str(operator_profile)], output="screen"),
    ]
    if use_et08:
        actions.append(Node(package="engibot_operator_reference", executable="et08_receiver",
                            parameters=[{"device": serial_device}], output="screen"))
    if use_imu:
        imu_device = LaunchConfiguration("imu_device").perform(context)
        imu = parameters.get("gimbal", {})
        if not imu_device or not imu.get("imu_frame") or not imu.get("imu_topic"):
            raise ValueError("Yesense needs an explicit device and the calibrated imu_frame / imu_topic")
        actions.append(Node(package="yesense_std_ros2", executable="yesense_node_publisher",
                            parameters=[{"serial_port": imu_device, "baud_rate": 460800,
                                         "driver_type": "ros_serial", "frame_id": imu["imu_frame"],
                                         "imu_topic_ros": imu["imu_topic"], "imu_topic": "/chassis/imu_data"}],
                            output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("variant", default_value="mock", choices=["mock", "hardware", "gazebo"]),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("hardware_profile", default_value=""),
        DeclareLaunchArgument("operator_profile", default_value=""),
        DeclareLaunchArgument("can_fd", default_value=""),
        DeclareLaunchArgument("use_et08", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("et08_device", default_value=""),
        DeclareLaunchArgument("use_yesense", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("imu_device", default_value=""),
        OpaqueFunction(function=robot),
    ])
