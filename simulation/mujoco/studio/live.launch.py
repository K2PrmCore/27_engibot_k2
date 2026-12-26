"""Pair one WSL simulation with one local Windows Studio process."""

from pathlib import Path
import sys
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    here = Path(__file__).resolve().parent
    simulation = here.parent / "launch/simulation.launch.py"
    topic = f"/engibot_mujoco/viewer_{uuid4().hex}"
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments={"model": "robot", "world": "rmuc_2027",
                              "snapshot_topic": topic}.items(),
        ),
        ExecuteProcess(
            cmd=[sys.executable, "-B", str(here / "bridge.py"), topic],
            output="screen", on_exit=[Shutdown(reason="Windows 实时视图已退出")],
        ),
    ])
