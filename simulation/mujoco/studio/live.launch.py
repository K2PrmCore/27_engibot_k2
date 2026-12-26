"""Pair one WSL simulation with one local Windows Studio process."""

import os
from pathlib import Path
import sys
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start_live(context):
    here = Path(__file__).resolve().parent
    simulation = here.parent / "launch/simulation.launch.py"
    topic = f"/engibot_mujoco/viewer_{uuid4().hex}"
    args = {"model": "robot", "world": "rmuc_2027", "snapshot_topic": topic}
    command = [sys.executable, "-B", str(here / "bridge.py"), topic]
    if LaunchConfiguration("record").perform(context) == "true":
        args["telemetry_topic"] = topic + "/physics"
        command.append("--record")
    environment = []
    if LaunchConfiguration("keyboard").perform(context) == "true":
        args.update(operator="true", gamepad="false", et08="false")
        command.append("--keyboard")
        # Manager uses the same absolute topics as hardware. Keep keyboard input local.
        environment = [
            SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
            SetEnvironmentVariable("ROS_DOMAIN_ID", os.environ.get("K2_SIM_DOMAIN_ID", "87")),
        ]
    return [
        *environment,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments=args.items(),
        ),
        ExecuteProcess(
            cmd=command,
            output="screen", on_exit=[Shutdown(reason="Windows 实时视图已退出")],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("keyboard", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("record", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=start_live),
    ])
