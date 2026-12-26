"""板端录波。各话题独立写 CSV，保留原始时序，分析时再对齐。"""

import argparse
import csv
import json
import math
import shutil
import subprocess
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import yaml


ANALYSIS = Path(__file__).resolve().parents[1]
ROOT = ANALYSIS.parents[1]


def new_experiment(mechanism):
    folder = ANALYSIS / "experiments" / mechanism
    folder.mkdir(parents=True, exist_ok=True)
    number = max((int(p.name) for p in folder.iterdir() if p.name.isdigit()), default=0) + 1
    run = folder / f"{number:03d}"
    run.mkdir()
    (run / "data").mkdir()
    (run / "config").mkdir()
    return run


def git_info(*args):
    result = subprocess.run(
        ["git", "--no-optional-locks", *args], cwd=ROOT, text=True,
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
    )
    return result.stdout.strip() if result.returncode == 0 else None


def read_joints(msg, joints):
    indices = {name: i for i, name in enumerate(msg.name)}
    row = {}
    for joint in joints:
        index = indices.get(joint)
        for suffix, values in (("pos", msg.position), ("vel", msg.velocity), ("eff", msg.effort)):
            # 空白表示没有这项反馈，不能用零替代。
            present = index is not None and index < len(values)
            row[f"{joint}_{suffix}"] = values[index] if present else None
    return row


def read_gamepad(msg):
    fields = (
        "source", "is_online", "stream_session", "packet_sequence", "disconnect_seq",
        "buttons", "left_trigger", "right_trigger", "left_stick_x", "left_stick_y",
        "right_stick_x", "right_stick_y", "sa", "sb", "sc", "sd",
    )
    return {field: getattr(msg, field) for field in fields}


def read_status(msg):
    status = json.loads(msg.data)
    fields = (
        "source", "online", "armed", "scene", "sa", "sb", "destination",
        "fric_armed", "shooter_gravity", "handover_blocked", "zero_motion",
        "generation", "sequence",
    )
    return {field: status.get(field) for field in fields}


class RecorderBase:
    """子类声明 mechanism、joints，并实现 configure 和 read_control。"""

    def configure(self):
        self.subscribe_control()
        self.subscribe_joint_states()

    def read_control(self, msg):
        raise NotImplementedError

    def subscribe_control(self):
        from engibot_interfaces.msg import ControlCommand

        def read(msg):
            return {
                "manager_session": msg.manager_session,
                "gen": msg.authorization_generation,
                "seq": msg.sequence,
                "source": msg.source,
                **self.read_control(msg),
            }

        self.subscribe("control", ControlCommand, "/robot/control", read)

    def subscribe_joint_states(self, name="joint_states", topic="/joint_states"):
        from sensor_msgs.msg import JointState

        self.subscribe(name, JointState, topic, lambda msg: read_joints(msg, self.joints))

    def subscribe(self, name, msg_type, topic, read):
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self.rows[name] = 0
        stream = self.files.enter_context((self.path / "data" / f"{name}.csv").open("x", newline=""))
        writer = csv.writer(stream)

        def callback(msg):
            t_ns = time.monotonic_ns()
            source_t_ns = None
            if hasattr(msg, "header"):
                stamp = msg.header.stamp
                source_t_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            row = read(msg)
            if self.rows[name] == 0:
                writer.writerow(["t_ns", "source_t_ns", *row])
            values = (int(x) if isinstance(x, bool) else x for x in row.values())
            writer.writerow([t_ns, source_t_ns, *values])
            self.rows[name] += 1

        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(msg_type, topic, callback, qos)

    def record(self, args):
        import rclpy
        from engibot_interfaces.msg import InputState
        from rclpy.executors import ExternalShutdownException
        from std_msgs.msg import String

        # 配置快照取自源码，运行时覆盖项需要写入 --changes。
        config = ROOT / "src" / "Controller" / self.mechanism / f"{self.mechanism}_controller" / "config"
        for path in config.glob("*.yaml"):
            shutil.copyfile(path, self.path / "config" / path.name)

        dirty = git_info("status", "--porcelain")
        metadata = {
            "id": self.path.name,
            "mechanism": self.mechanism,
            "name": args.name,
            "condition": args.condition,
            "changes": args.changes,
            "git_commit": git_info("rev-parse", "HEAD"),
            "git_dirty": bool(dirty) if dirty is not None else None,
            "requested_duration_s": args.sec,
            "rows": self.rows,
        }
        manifest = self.path / "experiment.yaml"

        with ExitStack() as self.files:
            self.subscribe("manager_status", String, "/robot/manager_status", read_status)
            self.subscribe("gamepad", InputState, "/input/gamepad/raw", read_gamepad)
            self.configure()

            print(f"录波 {self.path}，Ctrl+C 提前结束", flush=True)
            metadata["date"] = datetime.now().astimezone().isoformat(timespec="seconds")
            start_ns = metadata["start_ns"] = time.monotonic_ns()
            manifest.write_text(yaml.safe_dump(metadata, allow_unicode=True, sort_keys=False))
            try:
                while rclpy.ok() and (time.monotonic_ns() - start_ns) * 1e-9 < args.sec:
                    rclpy.spin_once(self.node, timeout_sec=0.05)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                metadata["duration_s"] = (time.monotonic_ns() - start_ns) * 1e-9
                manifest.write_text(yaml.safe_dump(metadata, allow_unicode=True, sort_keys=False))
        for name, count in self.rows.items():
            print(f"{name}.csv  {count} 行" if count else f"{name}.csv  未收到数据")

    def run(self):
        parser = argparse.ArgumentParser(description=f"{self.mechanism} 录波")
        parser.add_argument("--sec", type=float, default=60.0, help="录波秒数，默认 60")
        parser.add_argument("--name", default="", help="实验名")
        parser.add_argument("--condition", default="", help="工况，如着地、架空和负载")
        parser.add_argument("--changes", default="", help="本次改动和运行时参数覆盖")
        args = parser.parse_args()
        if not math.isfinite(args.sec) or args.sec <= 0:
            parser.error("--sec 应为正数")

        import rclpy

        rclpy.init(args=[])
        self.node = rclpy.create_node(f"{self.mechanism}_recorder")
        try:
            self.path = new_experiment(self.mechanism)
            self.rows = {}
            self.record(args)
        finally:
            self.node.destroy_node()
            rclpy.try_shutdown()
