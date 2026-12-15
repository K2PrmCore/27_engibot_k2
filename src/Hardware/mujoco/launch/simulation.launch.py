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


def viewer_unavailable():
    executable = Path(get_package_prefix("engibot_mujoco")) / "lib/engibot_mujoco/mujoco_viewer"
    if not os.access(executable, os.X_OK):
        return "mujoco_viewer missing. Install libglfw3-dev and rebuild with ENGIBOT_MUJOCO_VIEWER=ON"
    if not os.environ.get("DISPLAY"):
        return "DISPLAY is unset. Check WSLg or X11"
    return None


def start_simulation(context):
    mobile = LaunchConfiguration("model").perform(context) == "robot"
    controllers = LaunchConfiguration("controllers").perform(context) == "true"
    urdf_dir = Path(get_package_share_directory("engibot_description")) / "urdf"
    source = "engobot_urdf.xacro" if mobile else "engibot_arm_mujoco.urdf.xacro"
    robot = xacro.process_file(str(urdf_dir / source), mappings={"backend": "mujoco"})
    viewer = LaunchConfiguration("viewer").perform(context) == "true"
    actions = []
    if viewer:
        reason = viewer_unavailable()
        if reason:
            actions.append(LogInfo(msg=f"Viewer disabled. {reason}. Continuing headless."))
            viewer = False
        else:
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
            on_exit=[Shutdown(reason="Simulation exited")] if viewer else None,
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
    if viewer:
        # Only the simulation owns launch shutdown. Closing this window is local.
        actions.append(Node(
            package="engibot_mujoco",
            executable="mujoco_viewer",
            parameters=[{"robot_description": description}],
            output="screen",
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="robot", choices=["robot", "arm"]),
        DeclareLaunchArgument("controllers", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("viewer", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=start_simulation),
    ])
