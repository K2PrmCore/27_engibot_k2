"""仅上装（gantry + shooter）bringup：UpperDmCan + DjiCan 硬件 + gantry/shooter 控制器 + manager + 手柄输入。

只初始化 upper_dm_port（默认 can1，CAN-FD 1M/5M）与 dji_port（默认 can2，经典 CAN 1M），
不触碰底盘总线，台架可单独给上装上电调试；请勿与底盘 bringup 同时运行（共用 /robot/control 与
engibot_manager）。全车入口待整车装配后另行接线验证。

  ros2 launch engibot_upper_bringup engibot_upper.launch.py
  ros2 launch engibot_upper_bringup engibot_upper.launch.py inactive:=true   # 只装载不激活控制器

数据流：手柄 -> gamepad_capture_linux -> gamepad_input -> /input/gamepad/raw
        -> engibot_manager（源仲裁/授权） -> /robot/control
        -> gantry_controller / shooter_controller -> UpperDmCan / DjiCan
默认控制器随 spawner 激活，但 ControlCommand 初始为 MODE_DISABLED，电机使能由 manager 的
授权流程（手柄 A 键申请）控制；首次上电请确认龙门行程内与发射通道无弹。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    urdf = PathJoinSubstitution([
        FindPackageShare("engibot_description"), "urdf", "engibot_upper_urdf.xacro"])
    cm_yaml = PathJoinSubstitution([
        FindPackageShare("engibot_upper_bringup"), "config", "upper_controllers.yaml"])
    gantry_yaml = PathJoinSubstitution([
        FindPackageShare("gantry_controller"), "config", "gantry_controller.yaml"])
    shooter_yaml = PathJoinSubstitution([
        FindPackageShare("shooter_controller"), "config", "shooter_controller.yaml"])
    capture_script = PathJoinSubstitution([
        FindPackageShare("engibot_input"), "gamepad_tools", "gamepad_capture_linux.py"])

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ", urdf,
                " upper_dm_can_port:=", LaunchConfiguration("upper_dm_port"),
                " dji_can_port:=", LaunchConfiguration("dji_port"),
            ]),
            value_type=str,
        )
    }

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[cm_yaml],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager", "/controller_manager",
            ],
            output="screen",
        ),
        Node(
            package="engibot_manager",
            executable="engibot_manager_node",
            parameters=[{"vision_aim_topic": LaunchConfiguration("vision_aim_topic")}],
            output="screen",
        ),
        Node(
            package="engibot_input",
            executable="gamepad_input",
            parameters=[{
                "topic": "/input/gamepad/raw",
                "bind_address": "127.0.0.1",
                "port": 9876,
            }],
            output="screen",
        ),
        ExecuteProcess(
            cmd=["python3", capture_script, "--target", "127.0.0.1", "--port", "9876"],
            output="screen",
        ),
    ]

    # 两个控制器都经 spawner 参数装配：inactive:=true 时追加 --inactive 只装载不激活。
    inactive = LaunchConfiguration("inactive").perform(context).strip().lower() in ("true", "1", "yes")
    for name in ("gantry_controller", "shooter_controller"):
        args = [
            name,
            "--controller-manager", "/controller_manager",
            "--param-file", gantry_yaml if name == "gantry_controller" else shooter_yaml,
        ]
        if inactive:
            args.append("--inactive")
        nodes.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=args,
            output="screen",
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "upper_dm_port", default_value="can1",
            description="UpperDmCan 的 SocketCAN 接口（CAN-FD：gantry_y + shooter pitch/yaw）"),
        DeclareLaunchArgument(
            "dji_port", default_value="can_dji",
            description="DjiCan 的 SocketCAN 接口（经典 CAN：gantry_x + 3 个发射电机）"),
        DeclareLaunchArgument(
            "inactive", default_value="false",
            description="true 时 gantry/shooter 控制器仅装载不激活"),
        DeclareLaunchArgument(
            "vision_aim_topic", default_value="",
            description="非空（如 /vision/aim）时 engibot_manager 在已授权会话内接受视觉自瞄叠加"),
        OpaqueFunction(function=launch_setup),
    ])
