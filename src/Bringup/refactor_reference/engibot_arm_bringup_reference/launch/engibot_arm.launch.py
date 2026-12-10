from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    description_file = PathJoinSubstitution([
        FindPackageShare("engibot_description"),
        "urdf",
        "arm.urdf.xacro",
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
            Command([
                "xacro ", description_file,
                " arm_prefix:=engibot_arm_",
                " use_fake_hardware:=", LaunchConfiguration("use_fake_hardware"),
            ]),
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

    mit_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_mit_controller",
            "--controller-manager", "/controller_manager",
            "--param-file", mit_params_file,
            "--inactive",
        ],
        output="screen",
    )

    motion_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_motion_controller",
            "--controller-manager", "/controller_manager",
            "--param-file", motion_params_file,
            "--inactive",
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            choices=["true", "false"],
            description="Use ros2_control GenericSystem for the arm.",
        ),
        state_publisher,
        control_node,
        joint_state_spawner,
        mit_spawner,
        motion_spawner,
    ])