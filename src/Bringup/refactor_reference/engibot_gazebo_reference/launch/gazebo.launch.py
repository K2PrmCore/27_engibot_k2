from pathlib import Path
import os
from shlex import quote
from shutil import which

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def simulator(context):
    if not which("ign"):
        raise RuntimeError("Gazebo Sim Fortress is required (ignition-fortress). See GAZEBO.md.")
    package = Path(get_package_share_directory("engibot_gazebo_reference"))
    description = Path(get_package_share_directory("engibot_robot_description_reference"))
    bringup = Path(get_package_share_directory("engibot_robot_bringup_reference"))
    use_et08 = LaunchConfiguration("use_et08").perform(context) == "true"
    serial_device = LaunchConfiguration("et08_device").perform(context)
    if use_et08 and not serial_device:
        raise ValueError("Physical ET08 requires an explicit receiver serial device")
    operator_arg = LaunchConfiguration("operator_profile").perform(context)
    operator_profile = Path(operator_arg).expanduser().resolve() if operator_arg else (
        bringup / "config/operator.yaml")
    sim_time = {"use_sim_time": True}
    world = "engibot_v3"
    spawn_z = (package / "config/spawn_z.generated.txt").read_text(encoding="utf-8").strip()
    robot_description = {"robot_description": ParameterValue(
        Command(["xacro ", quote(str(package / "urdf/robot_gazebo.urdf.xacro"))]), value_type=str)}
    server = ExecuteProcess(
        cmd=["ign", "gazebo", "-s", "-v", "3", str(package / f"worlds/{world}.sdf")],
        output="screen")
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", world, "-name", world, "-topic", "/robot_description",
                            "-z", spawn_z])

    def spawners(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Gazebo model spawn process failed"))]
        common = ["-c", "/controller_manager", "--inactive", "--controller-manager-timeout", "60"]
        return [
            Node(package="controller_manager", executable="spawner", output="screen",
                 arguments=["joint_state_broadcaster", *common]),
            Node(package="controller_manager", executable="spawner", output="screen",
                 arguments=["engibot_robot_reference", *common,
                            "--param-file", str(description / "config/geometry.generated.yaml"),
                            "--param-file", str(package / "config/gazebo.generated.yaml")]),
        ]

    def bridge(name, connections, **kwargs):
        return Node(package="ros_gz_bridge", executable="parameter_bridge", name=name,
                    arguments=connections, output="screen", **kwargs)

    clock = f"/world/{world}/clock"
    imu = "/engibot_gazebo/imu"
    truth = "/engibot_gazebo/ground_truth"
    plugins = str(Path(get_package_prefix("gz_ros2_control")) / "lib")
    old_plugin_path = os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH")
    actions = [
        SetEnvironmentVariable("IGN_PARTITION", os.environ.get("IGN_PARTITION") or f"engibot_v3_{os.getpid()}"),
        SetEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH",
                               os.pathsep.join(filter(None, [plugins, old_plugin_path]))),
        RegisterEventHandler(OnProcessExit(
            target_action=server, on_exit=[EmitEvent(event=Shutdown(reason="Gazebo server stopped"))])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawners)),
        server,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description, sim_time], output="screen"),
        bridge("engibot_gazebo_clock", [f"{clock}@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
               remappings=[(clock, "/clock")]),
        bridge("engibot_gazebo_imu", [f"{imu}@sensor_msgs/msg/Imu[ignition.msgs.IMU"],
               parameters=[{"override_frame_id": "base_link"}]),
        bridge("engibot_gazebo_truth", [f"{truth}@nav_msgs/msg/Odometry[ignition.msgs.Odometry"]),
        Node(package="engibot_operator_reference", executable="et08_operator",
             parameters=[str(operator_profile), sim_time], output="screen"),
        spawn,
    ]
    if LaunchConfiguration("headless").perform(context) == "false":
        actions.append(ExecuteProcess(cmd=["ign", "gazebo", "-g", "-v", "3"], output="screen"))
    if use_et08:
        actions.append(Node(package="engibot_operator_reference", executable="et08_receiver",
                            parameters=[{"device": serial_device}], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("use_et08", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("et08_device", default_value=""),
        DeclareLaunchArgument("operator_profile", default_value=""),
        OpaqueFunction(function=simulator),
    ])
