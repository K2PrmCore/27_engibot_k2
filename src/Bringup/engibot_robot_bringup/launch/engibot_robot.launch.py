"""底盘 + 上装（gantry + shooter）联合台架 bringup：底盘 + MHE + 龙门 + 发射 一次拉起。

三条 CAN：ChassisCan（底盘 8 电机，CAN-FD）、UpperDmCan（gantry_y + shooter pitch/yaw，CAN-FD；
include_arm/include_gimbal 为 true 时同总线追加 arm 6 轴 + effector、gimbal_yaw，ID 不冲突）、
DjiCan（gantry_x + 3 个发射电机，经典 CAN）。URDF 入口 engibot_chassis_upper_urdf.xacro
（默认不含 arm/gimbal，避免轮询未接电机；接入时传 include_arm:=true include_gimbal:=true）。

  ros2 launch engibot_robot_bringup engibot_robot.launch.py \
      chassis_can_port:=can1 upper_dm_can_port:=can2 dji_can_port:=can3 use_imu:=true imu_port:=/dev/ttyACM0
  ros2 launch ... include_arm:=true include_gimbal:=true    # 装配 arm/gimbal（同 UpperDmCan 总线）
  ros2 launch ... inactive:=true    # 所有控制器只装载不激活

单 CM 统一 125 Hz（底盘 MPC 实测稳定频率；上装若需高频后续拆独立 CM）。
共用一套 engibot_manager / gamepad_input / /robot/control；MHE 参数来自 swerve_controller mhe.yaml。
include_gimbal 为 true 时 chassis_imu 自动启用 gimbal_yaw_joint 角速度扣除。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    urdf = PathJoinSubstitution([
        FindPackageShare("engibot_description"), "urdf", "engibot_chassis_upper_urdf.xacro"])
    cm_yaml = PathJoinSubstitution([
        FindPackageShare("engibot_robot_bringup"), "config", "robot_controllers.yaml"])
    swerve_yaml = PathJoinSubstitution([
        FindPackageShare("swerve_controller"), "config", "swerve_controller.yaml"])
    mhe_yaml = PathJoinSubstitution([
        FindPackageShare("swerve_controller"), "config", "mhe.yaml"])
    gantry_yaml = PathJoinSubstitution([
        FindPackageShare("gantry_controller"), "config", "gantry_controller.yaml"])
    shooter_yaml = PathJoinSubstitution([
        FindPackageShare("shooter_controller"), "config", "shooter_controller.yaml"])
    arm_yaml = PathJoinSubstitution([
        FindPackageShare("arm_controller"), "config", "arm_controller.yaml"])
    gimbal_yaml = PathJoinSubstitution([
        FindPackageShare("gimbal_controller"), "config", "gimbal_controller.yaml"])
    capture_script = PathJoinSubstitution([
        FindPackageShare("engibot_input"), "gamepad_tools", "gamepad_capture_linux.py"])

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ", urdf,
                " chassis_can_port:=", LaunchConfiguration("chassis_can_port"),
                " upper_dm_can_port:=", LaunchConfiguration("upper_dm_can_port"),
                " dji_can_port:=", LaunchConfiguration("dji_can_port"),
                " include_arm:=", LaunchConfiguration("include_arm"),
                " include_gimbal:=", LaunchConfiguration("include_gimbal"),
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
        Node(
            package="chassis_imu",
            executable="chassis_imu_node",
            # 未接 gimbal 时 gimbal_yaw_joint 传空串跳过云台角速度扣除
            parameters=[{
                "serial_port": LaunchConfiguration("imu_port"),
                "gimbal_yaw_joint": "gimbal_yaw_joint"
                    if LaunchConfiguration("include_gimbal").perform(context).strip().lower()
                        in ("true", "1", "yes") else "",
            }],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_imu")),
        ),
    ]

    inactive = LaunchConfiguration("inactive").perform(context).strip().lower() in ("true", "1", "yes")
    include_arm = LaunchConfiguration("include_arm").perform(context).strip().lower() in ("true", "1", "yes")
    include_gimbal = LaunchConfiguration("include_gimbal").perform(context).strip().lower() in ("true", "1", "yes")
    # swerve 需要额外挂 mhe.yaml；gantry/shooter 只挂各自参数文件。
    controller_params = [
        ("swerve_controller", [swerve_yaml, mhe_yaml]),
        ("gantry_controller", [gantry_yaml]),
        ("shooter_controller", [shooter_yaml]),
    ]
    # arm/gimbal 仅在 URDF 装配了对应机构时才装载激活。
    if include_arm:
        controller_params.append(("arm_controller", [arm_yaml]))
    if include_gimbal:
        controller_params.append(("gimbal_controller", [gimbal_yaml]))
    for name, param_files in controller_params:
        args = [name, "--controller-manager", "/controller_manager"]
        for pf in param_files:
            args += ["--param-file", pf]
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
        DeclareLaunchArgument("chassis_can_port", default_value="can0",
            description="ChassisCan 接口（底盘 swerve，CAN-FD）"),
        DeclareLaunchArgument("upper_dm_can_port", default_value="can1",
            description="UpperDmCan 接口（gantry_y + shooter pitch/yaw，CAN-FD）"),
        DeclareLaunchArgument("dji_can_port", default_value="can_dji",
            description="DjiCan 接口（gantry_x + 3 个发射电机，经典 CAN）"),
        DeclareLaunchArgument("include_arm", default_value="false",
            description="true 时 URDF 装配 arm（6 轴 + effector，挂 UpperDmCan）并激活 arm_controller"),
        DeclareLaunchArgument("include_gimbal", default_value="false",
            description="true 时 URDF 装配 gimbal_yaw（挂 UpperDmCan）并激活 gimbal_controller，"
                "chassis_imu 同步启用 gimbal_yaw_joint 角速度扣除"),
        DeclareLaunchArgument("use_imu", default_value="true",
            description="是否启动 chassis_imu"),
        DeclareLaunchArgument("imu_port", default_value="/dev/ttyACM0",
            description="chassis_imu 串口设备"),
        DeclareLaunchArgument("inactive", default_value="false",
            description="true 时所有控制器仅装载不激活"),
        DeclareLaunchArgument("vision_aim_topic", default_value="",
            description="非空（如 /vision/aim）时 engibot_manager 在已授权会话内接受视觉自瞄叠加"),
        OpaqueFunction(function=launch_setup),
    ])
