from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def start_simulation(context):
    mobile = LaunchConfiguration("model").perform(context) == "robot"
    controllers = LaunchConfiguration("controllers").perform(context) == "true"
    urdf_dir = Path(get_package_share_directory("engibot_description")) / "urdf"
    source = "engobot_urdf.xacro" if mobile else "engibot_arm_mujoco.urdf.xacro"
    description = xacro.process_file(
        str(urdf_dir / source), mappings={"backend": "mujoco"}
    ).toxml()

    plugins = {"joint_state_broadcaster": "joint_state_broadcaster/JointStateBroadcaster"}
    arguments = []
    if controllers:
        # Load the chainable consumers before their reference producers.
        plugins["arm_mit_controller"] = "arm_mit_controller/ArmMitController"
        plugins["arm_motion_controller"] = "arm_motion_controller/ArmMotionController"
        if mobile:
            plugins["swerve_mit_controller"] = "swerve_mit_controller/SwerveMitController"
            plugins["swerve_mpc_controller"] = "swerve_mpc_controller/SwerveMpcController"
        for name in ("arm_mit_controller", "arm_motion_controller"):
            config = Path(get_package_share_directory(name)) / "config" / f"{name}.yaml"
            arguments.extend(["--param-file", str(config)])

    parameters = {
        "robot_description": ParameterValue(description, value_type=str),
        "update_rate": 1000,
        "use_sim_time": False,
        **{f"{name}.type": plugin for name, plugin in plugins.items()},
    }
    return [
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[parameters],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[*plugins, "--activate-as-group", "--controller-manager-timeout", "30",
                       *arguments],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="robot", choices=["robot", "arm"]),
        DeclareLaunchArgument("controllers", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=start_simulation),
    ])
