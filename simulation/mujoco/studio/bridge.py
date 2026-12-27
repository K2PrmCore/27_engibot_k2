"""Forward one ROS snapshot stream to Windows over the child's stdin."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray, String


def main(topic, keyboard=False, record=False, ridge=False, flat=False, gas=False,
         control_rate_hz=1000, mhe=False, require_loads=False, mhe_correction="full"):
    if ridge:
        command = [sys.executable, "-B", "-u", str(Path(__file__).with_name("ridge_trial.py"))]
        if flat:
            command.append("--flat")
    else:
        viewer = Path(__file__).with_name("windows_viewer.py")
        win_path = subprocess.check_output(["wslpath", "-w", str(viewer)], text=True).strip()
        command = ["python.exe", "-B", "-u", win_path]
        if gas:
            command.append("--gas")
    # Both the terminal and ros2 launch can signal the bridge on Ctrl+C.
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("studio_bridge")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    recorder = None
    if record:
        from engibot_interfaces.msg import ControlCommand
        from recording import ROOT, Recorder
        recorder = Recorder(ROOT / "ridge" if ridge else ROOT, world="flat" if flat else "rmuc_2027",
                            control_rate_hz=control_rate_hz, mhe=mhe, mhe_correction=mhe_correction)
        node.create_subscription(ControlCommand, "/robot/control", recorder.command, qos)

        def physics(message):
            nonlocal require_loads
            if require_loads:
                if "_steer_load_nm" not in message.layout.dim[0].label:
                    raise RuntimeError("当前仿真后端不支持转向负载，请先重新编译 engibot_mujoco")
                require_loads = False
            recorder.physics(message)

        node.create_subscription(Float64MultiArray, topic + "/physics", physics, qos)
        names_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, topic + "/physics/geoms", recorder.geometry_names, names_qos)
    if keyboard:
        from keyboard import KeyboardInput
        keys = KeyboardInput(node, recorder)
        command.append("--keyboard")
    if record or keyboard:
        last_mode = None

        def report_mode(message):
            nonlocal last_mode
            status = json.loads(message.data)
            if recorder:
                recorder.manager(status)
            if not keyboard:
                return
            armed = status["source"] == "gamepad" and status["armed"]
            keys.report_manager(armed)
            arm = {1: "Hold", 2: "JointFollow", 3: "Gravity"}.get(status["sb"])
            mode = "底盘" if status["scene"] == 1 else f"机械臂 {arm}"
            mode = mode if armed else "未使能，松开方向键后按 E"
            if mode != last_mode:
                node.get_logger().info(f"Manager 键盘状态：{mode}")
                last_mode = mode

        node.create_subscription(String, "/robot/manager_status", report_mode, 1)
    process = subprocess.Popen(command, stdin=subprocess.PIPE, start_new_session=True,
                               stdout=subprocess.PIPE if keyboard else None)
    fd = process.stdin.fileno()
    pipe_limit = os.fpathconf(fd, "PC_PIPE_BUF")
    skipped = 0
    layout = None
    sim_time = 0.0
    if keyboard:
        os.set_blocking(process.stdout.fileno(), False)
        node.create_timer(0.01, lambda: keys.poll(process.stdout, sim_time))
        node.get_logger().info("键盘模式：回中按 E 使能，WASD 平移，J/L 转向，X 或空格撤销")

    def forward(snapshot):
        nonlocal layout, sim_time, skipped
        if layout is None:
            dim, = snapshot.layout.dim
            if snapshot.layout.data_offset or dim.size != dim.stride or dim.size != len(snapshot.data):
                raise ValueError("快照维度无效")
            layout = snapshot.layout
            process.stdin.write((dim.label + "\n").encode("utf-8"))
            process.stdin.flush()
            os.set_blocking(fd, False)
            node.get_logger().info(f"已收到 {topic} 的状态快照")
        elif layout != snapshot.layout:
            raise ValueError("运行中快照布局发生变化")
        sim_time = snapshot.data[0]
        if recorder:
            recorder.frame(sim_time, layout.dim[0].label, snapshot.data)
        payload = snapshot.data.tolist()
        if keyboard:
            payload = {"state": payload, "keyboard": keys.status()}
        frame = (json.dumps(payload, allow_nan=False) + "\n").encode("ascii")
        # A nonblocking pipe write up to PIPE_BUF succeeds in full or not at all.
        # Never stall the recorder or keyboard timer while Windows loads the scene.
        if len(frame) > pipe_limit:
            raise ValueError("Studio 快照超过管道单次原子写入长度")
        try:
            os.write(fd, frame)
        except BlockingIOError:
            skipped += 1

    node.create_subscription(Float64MultiArray, topic, forward, qos)
    try:
        while not stopping and rclpy.ok() and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        pass
    finally:
        if keyboard and rclpy.ok():
            keys.update(None)
        if recorder:
            recorder.close()
        if skipped:
            node.get_logger().info(f"Windows 显示管道繁忙，跳过 {skipped} 帧显示，记录独立计数")
        node.destroy_node()
        rclpy.try_shutdown()
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait()
    return process.returncode


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("topic")
    parser.add_argument("--control-rate-hz", type=int, default=1000)
    parser.add_argument("--mhe-correction", default="full")
    for flag in ("keyboard", "record", "ridge", "flat", "gas", "mhe", "require-loads"):
        parser.add_argument("--" + flag, action="store_true")
    sys.exit(main(**vars(parser.parse_args())))
