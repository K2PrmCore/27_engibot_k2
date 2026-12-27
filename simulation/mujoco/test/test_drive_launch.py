"""Check launch settings in the sourced WSL workspace without starting ROS nodes."""

from pathlib import Path
import runpy
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument


ROOT = Path(__file__).resolve().parents[1]
SIM = runpy.run_path(str(ROOT / "launch/simulation.launch.py"))
LIVE = runpy.run_path(str(ROOT / "studio/live.launch.py"))


def settings(module, **options):
    context = LaunchContext()
    context.launch_configurations.update(options)
    for item in module["generate_launch_description"]().entities:
        if isinstance(item, DeclareLaunchArgument):
            item.execute(context)
    return context


def backend(**options):
    context = settings(SIM, **options)
    start = SIM["start_simulation"]
    with patch.dict(start.__globals__, Node=lambda **args: args):
        control, spawner, *_ = start(context)
    params = control["parameters"][0]
    robot = ET.fromstring(params["robot_description"].evaluate(context))
    loads = robot.findtext("ros2_control/hardware/param[@name='steer_load_nm']")
    mhe = any(str(arg).endswith("/mhe.yaml") for arg in spawner["arguments"])
    return params["update_rate"], mhe, loads, robot


class DriveLaunchTest(unittest.TestCase):
    def test_baseline(self):
        self.assertEqual(backend()[:3], (1000, False, "0.0 0.0 0.0 0.0"))
        self.assertEqual(backend(model="arm")[:3], (1000, False, None))

    def test_chassis_rate_keeps_physics_step_and_load_order(self):
        rate, mhe, loads, robot = backend(control_rate_hz="125", mhe="true",
                                         steer_load_nm=".017,0,-.01,.02", suspension="gas")
        self.assertEqual((rate, mhe), (125, True))
        self.assertEqual(loads, "0.017 0.0 -0.01 0.02")
        self.assertEqual(float(robot.find("mujoco/option").get("timestep")), .001)
        self.assertEqual(len(robot.findall("joint[@type='prismatic']")), 4)

    def test_load_validation(self):
        self.assertEqual(SIM["steer_loads"]("-.017"), [-.017] * 4)
        for text in ("", "nan", "inf", "0,.1", "1,,2,3", ".1,.2,.3,.4,.5"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                SIM["steer_loads"](text)
        with self.assertRaises(RuntimeError):
            backend(model="arm", steer_load_nm=".017")

    def test_mhe_correction(self):
        with self.assertRaises(RuntimeError):
            backend(mhe_correction="parameters_only")
        start = SIM["start_simulation"]
        for mode in ("full", "no_steer_omega", "no_steer_angle", "parameters_only"):
            with self.subTest(mode=mode), patch.dict(start.__globals__, Node=lambda **args: args):
                control, *_ = start(settings(SIM, mhe="true", mhe_correction=mode))
                self.assertEqual(control["additional_env"]["SWERVE_MHE_CORRECTION"], mode)

    def test_ridge_passes_settings_to_backend_and_recorder(self):
        context = settings(LIVE, ridge="true", control_rate_hz="125", mhe="true",
                           steer_load_nm="0.017", mhe_correction="no_steer_omega")
        start = LIVE["start_live"]
        with patch.dict(start.__globals__, ExecuteProcess=lambda **args: args["cmd"],
                        IncludeLaunchDescription=lambda source, launch_arguments: dict(launch_arguments)):
            *_, args, command = start(context)
        self.assertEqual(args["control_rate_hz"], "125")
        self.assertEqual(args["mhe"], "true")
        self.assertEqual(args["mhe_correction"], "no_steer_omega")
        self.assertEqual(command[command.index("--mhe-correction") + 1], args["mhe_correction"])
        self.assertEqual(args["steer_load_nm"], "0.017")
        self.assertEqual(command[command.index("--control-rate-hz") + 1], "125")
        self.assertIn("--mhe", command)
        self.assertIn("--require-loads", command)


if __name__ == "__main__":
    unittest.main()
