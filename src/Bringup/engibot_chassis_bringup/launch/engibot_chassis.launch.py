"""仅底盘（swerve）bringup：ChassisCan 硬件 + swerve_controller + manager + 手柄输入 + IMU。

只初始化 chassis_can_port（默认 can0），不触碰 can1/can2，台架上可安全调试。

  ros2 launch engibot_chassis_bringup engibot_chassis.launch.py                     # 实车
  ros2 launch engibot_chassis_bringup engibot_chassis.launch.py use_imu:=false      # 台架无 IMU
  ros2 launch engibot_chassis_bringup engibot_chassis.launch.py inactive:=true      # swerve 只装载不激活

数据流：手柄 -> gamepad_capture_linux -> gamepad_input -> /input/gamepad/raw
        -> engibot_manager（源仲裁/授权） -> /robot/control -> swerve_controller -> ChassisCan
默认 swerve_controller 会随 spawner 激活，但 ControlCommand 初始为 MODE_DISABLED，
电机使能由 manager 的授权流程（手柄 A 键申请）控制；首次上电请留心轮子姿态。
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
        FindPackageShare("engibot_description"), "urdf", "engibot_chassis_urdf.xacro"])
    cm_yaml = PathJoinSubstitution([
        FindPackageShare("engibot_chassis_bringup"), "config", "chassis_controllers.yaml"])
    swerve_yaml = PathJoinSubstitution([
        FindPackageShare("swerve_controller"), "config", "swerve_controller.yaml"])
    mhe_yaml = PathJoinSubstitution([
        FindPackageShare("swerve_controller"), "config", "mhe.yaml"])
    capture_script = PathJoinSubstitution([
        FindPackageShare("engibot_input"), "gamepad_tools", "gamepad_capture_linux.py"])

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", urdf, " chassis_can_port:=", LaunchConfiguration("chassis_can_port")]),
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
            # 纯底盘台架：无云台关节，gimbal_yaw_joint 传空串跳过云台角速度扣除
            parameters=[{
                "serial_port": LaunchConfiguration("imu_port"),
                "gimbal_yaw_joint": "",
            }],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_imu")),
        ),
    ]

    # swerve spawner 单独放在 OpaqueFunction 里组装参数：inactive:=true 时追加 --inactive，
    # 仅装载不激活，供台架验证接口映射。
    swerve_args = [
        "swerve_controller",
        "--controller-manager", "/controller_manager",
        "--param-file", swerve_yaml,
        "--param-file", mhe_yaml,
    ]
    if LaunchConfiguration("inactive").perform(context).strip().lower() in ("true", "1", "yes"):
        swerve_args.append("--inactive")
    nodes.append(Node(
        package="controller_manager",
        executable="spawner",
        arguments=swerve_args,
        output="screen",
    ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "chassis_can_port", default_value="can0",
            description="ChassisCan 的 SocketCAN 接口（CAN-FD）"),
        DeclareLaunchArgument(
            "use_imu", default_value="true",
            description="是否启动 chassis_imu（serial_port 默认 /dev/imu）"),
        DeclareLaunchArgument(
            "imu_port", default_value="/dev/imu",
            description="chassis_imu 串口设备"),
        DeclareLaunchArgument(
            "inactive", default_value="false",
            description="true 时 swerve_controller 仅装载不激活"),
        OpaqueFunction(function=launch_setup),
    ])
