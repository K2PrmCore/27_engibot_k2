from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def require_can_port(context):
    can_port = LaunchConfiguration("can_port").perform(context)
    if not can_port or any(character.isspace() for character in can_port):
        raise RuntimeError(
            "固定机械臂硬件启动需要显式且已核验的 can_port。"
            "本入口不假定任何 CAN 接口、总线时序或电机零偏校准；"
            "仅控制 joint_1..joint_6，不启动末端执行器电机。"
        )
    return []


def generate_launch_description():
    can_port = LaunchConfiguration("can_port")

    description_file = PathJoinSubstitution([
        FindPackageShare("engibot_description"),
        "urdf",
        "engibot_arm_hardware.urdf.xacro",
    ])

    controllers_file = PathJoinSubstitution([
        FindPackageShare("engibot_arm_bringup"),
        "config",
        "controllers.yaml",
    ])

    mit_params_file = PathJoinSubstitution([
        FindPackageShare("arm_mit_controller"),
        "config",
        "arm_mit_controller.yaml",
    ])

    motion_params_file = PathJoinSubstitution([
        FindPackageShare("arm_motion_controller"),
        "config",
        "arm_motion_controller.yaml",
    ])

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", description_file, " can_port:=", can_port]),
            value_type=str,
        )
    }

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controllers_file],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
        ],
        output="screen",
    )

    # Load the lower chainable controller before the upper controller that
    # claims its reference interfaces. Keep both inactive on real hardware so
    # startup never activates or authorizes the arm implicitly.
    chain_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_mit_controller",
            "arm_motion_controller",
            "--controller-manager", "/controller_manager",
            "--param-file", mit_params_file,
            "--param-file", motion_params_file,
            "--inactive",
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "can_port",
            default_value="",
            description="Verified CAN interface for the fixed arm (required)",
        ),
        OpaqueFunction(function=require_can_port),
        state_publisher,
        control_node,
        joint_state_spawner,
        chain_spawner,
    ])
