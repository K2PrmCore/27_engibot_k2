import os
from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def viewer_unavailable(executable="mujoco_viewer"):
    path = Path(get_package_prefix("engibot_mujoco")) / "lib/engibot_mujoco" / executable
    if not os.access(path, os.X_OK):
        return f"缺少 {executable}。请安装 libglfw3-dev 并以 ENGIBOT_MUJOCO_VIEWER=ON 重新构建"
    if not os.environ.get("DISPLAY"):
        return "未设置 DISPLAY。请检查 WSLg 或 X11"
    return None


def world_unavailable(world):
    try:
        path = Path(get_package_share_directory("engibot_worlds")) / "scenes" / world / "scene.xml"
    except Exception as error:
        return f"engibot_worlds 不可用：{error}"
    if not path.is_file():
        return f"未知世界 '{world}'：{path} 不存在"
    return None


def set_hardware_param(robot, name, value):
    controls = robot.getElementsByTagName("ros2_control")
    hardware_list = controls[0].getElementsByTagName("hardware") if controls else []
    if not hardware_list:
        raise RuntimeError("robot_description 中没有 ros2_control 硬件配置")
    hardware = hardware_list[0]
    for param in hardware.getElementsByTagName("param"):
        if param.getAttribute("name") == name:
            while param.firstChild:
                param.removeChild(param.firstChild)
            param.appendChild(robot.createTextNode(value))
            return
    param = robot.createElement("param")
    param.setAttribute("name", name)
    param.appendChild(robot.createTextNode(value))
    hardware.appendChild(param)


def start_simulation(context):
    mobile = LaunchConfiguration("model").perform(context) == "robot"
    controllers = LaunchConfiguration("controllers").perform(context) == "true"
    viewer = LaunchConfiguration("viewer").perform(context) == "true"
    cameras = LaunchConfiguration("cameras").perform(context) == "true"
    operator = LaunchConfiguration("operator").perform(context) == "true"
    mhe = LaunchConfiguration("mhe", default="false").perform(context) == "true"
    gamepad = LaunchConfiguration("gamepad").perform(context) == "true"
    gamepad_port_text = LaunchConfiguration("gamepad_port").perform(context)
    gamepad_bind = LaunchConfiguration("gamepad_bind").perform(context)
    gamepad_peer = LaunchConfiguration("gamepad_peer").perform(context)
    et08 = LaunchConfiguration("et08").perform(context) == "true"
    et08_port = LaunchConfiguration("et08_port").perform(context)
    world = LaunchConfiguration("world").perform(context)
    if operator and (not mobile or not controllers):
        raise RuntimeError("operator:=true 需要 model:=robot 且 controllers:=true")
    if mhe and (not mobile or not controllers):
        raise RuntimeError("mhe:=true 需要 model:=robot 且 controllers:=true")
    world_error = world_unavailable(world)
    if world_error:
        raise RuntimeError(world_error)
    urdf_dir = Path(get_package_share_directory("engibot_mujoco")) / "urdf"
    source = "engibot_mujoco.urdf.xacro" if mobile else "engibot_arm_mujoco.urdf.xacro"
    robot = xacro.process_file(str(urdf_dir / source))
    if mobile:
        set_hardware_param(robot, "world", world)
    actions = []
    if viewer:
        reason = viewer_unavailable("mujoco_viewer")
        if reason:
            actions.append(LogInfo(msg=f"视图窗口已禁用。{reason}。继续以无界面模式运行。"))
            viewer = False
    if cameras:
        reason = viewer_unavailable("mujoco_camera")
        if reason:
            actions.append(LogInfo(msg=f"相机已禁用。{reason}。继续以无界面模式运行。"))
            cameras = False
    if viewer or cameras:
        # A private stream per launch prevents mixing states from different runs.
        hardware = robot.getElementsByTagName("ros2_control")[0].getElementsByTagName("hardware")[0]
        topic = robot.createElement("param")
        topic.setAttribute("name", "viewer_topic")
        topic.appendChild(robot.createTextNode(f"/engibot_mujoco/viewer_{uuid4().hex}"))
        hardware.appendChild(topic)
    description = ParameterValue(robot.toxml(), value_type=str)

    plugins = {"joint_state_broadcaster": "joint_state_broadcaster/JointStateBroadcaster"}
    arguments = []
    if controllers:
        # Load every lower chainable controller before the upper controller
        # that claims its reference interfaces. All controllers use their
        # formal base YAML; operator only selects the gimbal/operator nodes.
        plugins["arm_mit_controller"] = "arm_mit_controller/ArmMitController"
        if mobile:
            plugins["swerve_mit_controller"] = "swerve_mit_controller/SwerveMitController"
        if operator:
            plugins["gimbal_mit_controller"] = "gimbal_mit_controller/GimbalMitController"
        plugins["arm_motion_controller"] = "arm_motion_controller/ArmMotionController"
        if mobile:
            plugins["swerve_mpc_controller"] = "swerve_mpc_controller/SwerveMpcController"
        if operator:
            plugins["gimbal_motion_controller"] = "gimbal_motion_controller/GimbalMotionController"
        for name in ("arm_mit_controller", "arm_motion_controller"):
            config = Path(get_package_share_directory(name)) / "config" / f"{name}.yaml"
            arguments.extend(["--param-file", str(config)])
        if mobile:
            for name in ("swerve_mit_controller", "swerve_mpc_controller"):
                config = Path(get_package_share_directory(name)) / "config" / f"{name}.yaml"
                arguments.extend(["--param-file", str(config)])
        if operator:
            for name in ("gimbal_mit_controller", "gimbal_motion_controller"):
                config = Path(get_package_share_directory(name)) / "config" / f"{name}.yaml"
                arguments.extend(["--param-file", str(config)])
        if mhe:
            config = Path(get_package_share_directory("swerve_mpc_controller")) / "config" / "mhe.yaml"
            arguments.extend(["--param-file", str(config)])

    parameters = {
        "robot_description": description,
        "update_rate": 1000,
        "use_sim_time": False,
        **{f"{name}.type": plugin for name, plugin in plugins.items()},
    }
    actions.extend([
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[parameters],
            on_exit=[Shutdown(reason="仿真已退出")] if (viewer or cameras) else None,
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[*plugins, "--activate-as-group", "--controller-manager-timeout", "30",
                       *arguments],
            output="screen",
        ),
    ])
    if operator:
        actions.append(Node(
            package="engibot_manager",
            executable="engibot_manager_node",
            output="screen",
        ))
        if gamepad:
            try:
                gamepad_port = int(gamepad_port_text)
            except ValueError as error:
                raise RuntimeError(f"gamepad_port 必须是整数：{gamepad_port_text}") from error
            if not 1 <= gamepad_port <= 65535:
                raise RuntimeError("gamepad_port 必须在 1..65535 内")
            actions.append(Node(
                package="engibot_input",
                executable="gamepad_input",
                parameters=[{
                    "bind_address": gamepad_bind,
                    "port": gamepad_port,
                    "peer_address": gamepad_peer,
                }],
                output="screen",
            ))
        if et08:
            actions.append(Node(
                package="engibot_input",
                executable="et08_input",
                parameters=[{"port": et08_port}],
                output="screen",
            ))
    if viewer:
        # Only the simulation owns launch shutdown. Closing this window is local.
        actions.append(Node(
            package="engibot_mujoco",
            executable="mujoco_viewer",
            parameters=[{"robot_description": description}],
            output="screen",
        ))
    if cameras:
        actions.append(Node(
            package="engibot_mujoco",
            executable="mujoco_camera",
            parameters=[{"robot_description": description}],
            output="screen",
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="robot", choices=["robot", "arm"]),
        DeclareLaunchArgument("controllers", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("viewer", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("cameras", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value="flat"),
        DeclareLaunchArgument("operator", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("mhe", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("gamepad", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("gamepad_port", default_value="9876"),
        DeclareLaunchArgument("gamepad_bind", default_value="127.0.0.1"),
        DeclareLaunchArgument("gamepad_peer", default_value=""),
        DeclareLaunchArgument("et08", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("et08_port", default_value="/dev/et08"),
        OpaqueFunction(function=start_simulation),
    ])
