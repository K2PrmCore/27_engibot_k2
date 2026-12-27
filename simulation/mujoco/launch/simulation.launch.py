import math
import os
import sys
from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

sys.path.insert(0, str(Path(__file__).resolve().parent))
from suspension import apply_suspension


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


def steer_loads(text):
    """Signed joint loads in N·m, ordered FL, RL, RR, FR like wheel_bodies."""
    try:
        values = [float(part) for part in text.split(",")]
    except ValueError as error:
        raise ValueError("steer_load_nm 需要一个数或四个逗号分隔的数") from error
    if len(values) == 1:
        values *= 4
    if len(values) != 4 or not all(map(math.isfinite, values)):
        raise ValueError("steer_load_nm 需要一个或四个有限数，顺序为左前、左后、右后、右前")
    return values


def start_simulation(context):
    mobile = LaunchConfiguration("model").perform(context) == "robot"
    suspension = LaunchConfiguration("suspension", default="rigid").perform(context)
    if not mobile and suspension != "rigid":
        raise RuntimeError("suspension:=gas 仅用于 model:=robot")
    controllers = LaunchConfiguration("controllers").perform(context) == "true"
    viewer = LaunchConfiguration("viewer").perform(context) == "true"
    cameras = LaunchConfiguration("cameras").perform(context) == "true"
    snapshot_topic = LaunchConfiguration("snapshot_topic", default="").perform(context)
    telemetry_topic = LaunchConfiguration("telemetry_topic", default="").perform(context)
    operator = LaunchConfiguration("operator").perform(context) == "true"
    mhe = LaunchConfiguration("mhe", default="false").perform(context) == "true"
    correction = LaunchConfiguration("mhe_correction", default="full").perform(context)
    rate = int(LaunchConfiguration("control_rate_hz", default="1000").perform(context))
    loads = steer_loads(LaunchConfiguration("steer_load_nm", default="0").perform(context))
    if not mobile and (any(loads) or rate != 1000):
        raise RuntimeError("转向负载和 125 Hz 控制对照仅用于 model:=robot")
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
    if not mhe and correction != "full":
        raise RuntimeError("选择 MHE 修正项需要 mhe:=true")
    world_error = world_unavailable(world)
    if world_error:
        raise RuntimeError(world_error)
    urdf_dir = Path(get_package_share_directory("engibot_mujoco")) / "urdf"
    source = "engibot_mujoco.urdf.xacro" if mobile else "engibot_arm_mujoco.urdf.xacro"
    robot = xacro.process_file(str(urdf_dir / source))
    if mobile:
        apply_suspension(robot, suspension)
        set_hardware_param(robot, "world", world)
        set_hardware_param(robot, "steer_load_nm", " ".join(map(str, loads)))
        tolerance = LaunchConfiguration("ccd_tolerance").perform(context)
        if tolerance:
            robot.getElementsByTagName("mujoco")[0].getElementsByTagName("option")[0].setAttribute(
                "ccd_tolerance", tolerance)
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
    if viewer or cameras or snapshot_topic:
        # A private stream per launch prevents mixing states from different runs.
        set_hardware_param(robot, "viewer_topic", snapshot_topic or f"/engibot_mujoco/viewer_{uuid4().hex}")
    if mobile and snapshot_topic and telemetry_topic:
        set_hardware_param(robot, "telemetry_topic", telemetry_topic)
    description = ParameterValue(robot.toxml(), value_type=str)

    plugins = {"joint_state_broadcaster": "joint_state_broadcaster/JointStateBroadcaster"}
    arguments = []
    if controllers:
        # 每机构只加载一个合并控制器；所有控制器使用各自 YAML，
        # operator 只决定是否加载 Gimbal 与操作输入节点。
        plugins["arm_controller"] = "arm_controller/ArmController"
        if mobile:
            plugins["swerve_controller"] = "swerve_controller/SwerveController"
        if operator:
            plugins["gimbal_controller"] = "gimbal_controller/GimbalController"
        config = Path(get_package_share_directory("arm_controller")) / "config" / "arm_controller.yaml"
        arguments.extend(["--param-file", str(config)])
        if mobile:
            config = Path(get_package_share_directory("swerve_controller")) / "config" / "swerve_controller.yaml"
            arguments.extend(["--param-file", str(config)])
        if operator:
            config = Path(get_package_share_directory("gimbal_controller")) / "config" / "gimbal_controller.yaml"
            arguments.extend(["--param-file", str(config)])
        if mhe:
            config = Path(get_package_share_directory("swerve_controller")) / "config" / "mhe.yaml"
            arguments.extend(["--param-file", str(config)])

    parameters = {
        "robot_description": description,
        "update_rate": rate,
        "use_sim_time": False,
        **{f"{name}.type": plugin for name, plugin in plugins.items()},
    }
    actions.extend([
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            additional_env={"SWERVE_MHE_CORRECTION": correction},
            parameters=[parameters],
            on_exit=[Shutdown(reason="仿真已退出")] if (viewer or cameras or snapshot_topic) else None,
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
        DeclareLaunchArgument("suspension", default_value="rigid", choices=["rigid", "gas"]),
        DeclareLaunchArgument("controllers", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("viewer", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("snapshot_topic", default_value=""),
        DeclareLaunchArgument("telemetry_topic", default_value=""),
        DeclareLaunchArgument("cameras", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value="flat"),
        DeclareLaunchArgument("ccd_tolerance", default_value="", choices=["", "1e-6", "1e-8"]),
        DeclareLaunchArgument("operator", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("mhe", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("mhe_correction", default_value="full",
                              choices=["full", "no_steer_omega", "no_steer_angle", "parameters_only"]),
        DeclareLaunchArgument("control_rate_hz", default_value="1000", choices=["1000", "125"]),
        DeclareLaunchArgument("steer_load_nm", default_value="0"),
        DeclareLaunchArgument("gamepad", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("gamepad_port", default_value="9876"),
        DeclareLaunchArgument("gamepad_bind", default_value="127.0.0.1"),
        DeclareLaunchArgument("gamepad_peer", default_value=""),
        DeclareLaunchArgument("et08", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("et08_port", default_value="/dev/et08"),
        OpaqueFunction(function=start_simulation),
    ])
