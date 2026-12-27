"""Pair one WSL simulation with one local Windows Studio process."""

import os
from pathlib import Path
import subprocess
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
    args["ccd_tolerance"] = LaunchConfiguration("ccd_tolerance").perform(context)
    args["suspension"] = LaunchConfiguration("suspension").perform(context)
    for name in ("control_rate_hz", "mhe", "mhe_correction", "steer_load_nm"):
        args[name] = LaunchConfiguration(name).perform(context)
    command = [sys.executable, "-B", str(here / "bridge.py"), topic]
    ridge = LaunchConfiguration("ridge").perform(context) == "true"
    if ridge:
        command.append("--ridge")
        args["world"] = LaunchConfiguration("world").perform(context)
        if args["world"] == "flat":
            command.append("--flat")
    elif LaunchConfiguration("world").perform(context) != "rmuc_2027":
        raise RuntimeError("平地对照需要 ridge:=true")
    else:
        subprocess.run([sys.executable, "-B", str(here / "export_preview.py"), "--live",
                        "--suspension", args["suspension"]], check=True)
        if args["suspension"] == "gas":
            command.append("--gas")
    if ridge or LaunchConfiguration("record").perform(context) == "true":
        args["telemetry_topic"] = topic + "/physics"
        command.append("--record")
        command.extend(["--control-rate-hz", args["control_rate_hz"]])
        if args["mhe"] == "true":
            command.extend(["--mhe", "--mhe-correction", args["mhe_correction"]])
        if any(float(value) for value in args["steer_load_nm"].split(",")):
            command.append("--require-loads")
    environment = []
    if ridge or LaunchConfiguration("keyboard").perform(context) == "true":
        args.update(operator="true", gamepad="false", et08="false")
        command.append("--keyboard")
        # Manager uses the same absolute topics as hardware. Keep keyboard input local.
        environment = [
            SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
            SetEnvironmentVariable("ROS_DOMAIN_ID", "92" if ridge else os.environ.get("K2_SIM_DOMAIN_ID", "87")),
        ]
    return [
        *environment,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation)),
            launch_arguments=args.items(),
        ),
        ExecuteProcess(
            cmd=command,
            output="screen", on_exit=[Shutdown(reason="横移复测已退出" if ridge else "Windows 实时视图已退出")],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("keyboard", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("ridge", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value="rmuc_2027", choices=["rmuc_2027", "flat"]),
        DeclareLaunchArgument("suspension", default_value="rigid", choices=["rigid", "gas"]),
        DeclareLaunchArgument("control_rate_hz", default_value="1000", choices=["1000", "125"]),
        DeclareLaunchArgument("mhe", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("mhe_correction", default_value="full",
                              choices=["full", "no_steer_omega", "no_steer_angle", "parameters_only"]),
        DeclareLaunchArgument("steer_load_nm", default_value="0"),
        DeclareLaunchArgument("ccd_tolerance", default_value="", choices=["", "1e-6", "1e-8"]),
        DeclareLaunchArgument("record", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=start_live),
    ])
