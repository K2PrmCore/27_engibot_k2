"""Forward one ROS snapshot stream to Windows over the child's stdin."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray, String


def main(topic, keyboard=False):
    viewer = Path(__file__).with_name("windows_viewer.py")
    win_path = subprocess.check_output(["wslpath", "-w", str(viewer)], text=True).strip()
    # Both the terminal and ros2 launch can signal the bridge on Ctrl+C.
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("studio_bridge")
    command = ["python.exe", "-B", "-u", win_path]
    if keyboard:
        from keyboard import KeyboardInput
        keys = KeyboardInput(node)
        command.append("--keyboard")
        last_mode = None

        def report_mode(message):
            nonlocal last_mode
            status = json.loads(message.data)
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
    layout = None
    sim_time = 0.0
    if keyboard:
        os.set_blocking(process.stdout.fileno(), False)
        node.create_timer(0.01, lambda: keys.poll(process.stdout, sim_time))
        node.get_logger().info("键盘模式：回中按 E 使能，WASD 平移，J/L 转向，X 或空格撤销")

    def forward(snapshot):
        nonlocal layout, sim_time
        if layout is None:
            dim, = snapshot.layout.dim
            if snapshot.layout.data_offset or dim.size != dim.stride or dim.size != len(snapshot.data):
                raise ValueError("快照维度无效")
            layout = snapshot.layout
            process.stdin.write((dim.label + "\n").encode("utf-8"))
            node.get_logger().info(f"已收到 {topic} 的状态快照")
        elif layout != snapshot.layout:
            raise ValueError("运行中快照布局发生变化")
        payload = snapshot.data.tolist()
        if keyboard:
            payload = {"state": payload, "keyboard": keys.status()}
        frame = json.dumps(payload, allow_nan=False)
        sim_time = snapshot.data[0]
        process.stdin.write((frame + "\n").encode("ascii"))
        process.stdin.flush()

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Float64MultiArray, topic, forward, qos)
    try:
        while not stopping and rclpy.ok() and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        pass
    finally:
        if keyboard and rclpy.ok():
            keys.update(None)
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
    sys.exit(main(sys.argv[1], "--keyboard" in sys.argv))
