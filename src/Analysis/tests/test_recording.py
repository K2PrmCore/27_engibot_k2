"""用工程实际的消息类型走一遍 CSV 和图表，不创建 ROS 节点。"""

import csv
import tempfile
import unittest
from types import SimpleNamespace
from contextlib import ExitStack
from itertools import count
from pathlib import Path
from unittest.mock import patch

from engibot_analysis_base.recorder import read_joints, read_status, read_gamepad
from arm.analyze import ArmAnalysis
from arm.record import ArmRecorder
from gantry.analyze import GantryAnalysis
from gantry.record import GantryRecorder
from gimbal.analyze import GimbalAnalysis
from gimbal.record import GimbalRecorder
from shooter.analyze import ShooterAnalysis
from shooter.record import ShooterRecorder
from swerve.analyze import SwerveAnalysis
from swerve.record import SwerveRecorder


class OfflineNode:
    """接收订阅配置，直接把内存消息交给录波回调。"""

    def __init__(self):
        self.callbacks = {}

    def create_subscription(self, msg_type, topic, callback, qos):
        self.callbacks[topic] = (msg_type, callback)

    def send(self, topic, **fields):
        msg_type, callback = self.callbacks[topic]
        callback(msg_type(**fields))


class RecordingTest(unittest.TestCase):
    def test_missing_and_reordered_joints(self):
        msg = SimpleNamespace(name=["y", "x"], position=[1., 2.], velocity=[3.], effort=[])
        row = read_joints(msg, ["x", "y", "z"])
        self.assertEqual(row["x_pos"], 2.)
        self.assertEqual(row["y_vel"], 3.)
        self.assertIsNone(row["x_vel"])
        self.assertIsNone(row["z_pos"])

    def test_mechanisms(self):
        cases = [
            (GantryRecorder, GantryAnalysis, "vx_rmse"),
            (GimbalRecorder, GimbalAnalysis, "yaw_rate_rmse"),
            (ArmRecorder, ArmAnalysis, "joint_1_follow_rmse"),
            (ShooterRecorder, ShooterAnalysis, "pitch_rate_rmse"),
            (SwerveRecorder, SwerveAnalysis, "wz_rmse"),
        ]
        for recorder, analysis, metric in cases:
            with self.subTest(mechanism=recorder.mechanism), tempfile.TemporaryDirectory() as folder:
                run = Path(folder) / recorder.mechanism / "001"
                run.mkdir(parents=True)
                self.check_mechanism(run, recorder(), analysis(), metric)

    def check_mechanism(self, folder, recorder, analysis, metric):
        recorder.path = folder
        (folder / "data").mkdir()
        node = recorder.node = OfflineNode()
        recorder.rows = {}
        with ExitStack() as recorder.files:
            # 固定时钟，避免首次导入消息类型耗时影响话题对齐。
            clock = SimpleNamespace(monotonic_ns=count(0, 1_000_000).__next__)
            recorder.files.enter_context(patch("engibot_analysis_base.recorder.time", clock))
            recorder.configure()
            if recorder.mechanism == "gantry":
                from engibot_interfaces.msg import InputState
                from std_msgs.msg import String

                recorder.subscribe("gamepad", InputState, "/input/gamepad/raw", read_gamepad)
                recorder.subscribe("manager_status", String, "/robot/manager_status", read_status)
                node.send("/input/gamepad/raw", left_stick_x=100)
                node.send("/robot/manager_status",
                          data='{"online":true,"armed":true,"handover_blocked":false,"scene":3}')
            joints = list(reversed(recorder.joints))
            for mode in [1, 2, 2, 3, 4, 5]:
                node.send("/robot/control", **{recorder.mechanism + "_mode": mode})
                if recorder.mechanism == "arm":
                    node.send("/leader_joint_states", name=joints, position=[1.] * len(joints))
                if recorder.mechanism == "swerve":
                    node.send("/chassis/imu")
                node.send("/joint_states", name=joints, position=[0.] * len(joints),
                          velocity=[1.] * len(joints), effort=[0.] * len(joints))

        with patch("engibot_analysis_base.analysis.EXPERIMENTS", folder.parent.parent), \
             patch("sys.argv", ["analyze", "--run", "001"]):
            analysis.run()
        with (folder / "metrics.csv").open() as file:
            metrics = {r["metric"]: r["value"] for r in csv.DictReader(file)}
        self.assertEqual(float(metrics[metric]), 0 if recorder.mechanism == "swerve" else 1)
        self.assertTrue((folder / "REPORT.md").is_file())
        self.assertTrue(any((folder / "figures").glob("*.png")))
        if recorder.mechanism == "gantry":
            self.assertTrue((folder / "figures" / "inputs.png").is_file())
            self.assertEqual(analysis.signal("armed", "manager_status")[0], 1)
            self.assertEqual(analysis.signal("left_stick_x", "gamepad")[0], 100)
