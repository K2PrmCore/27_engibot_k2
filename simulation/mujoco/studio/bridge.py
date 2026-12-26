"""Forward one ROS snapshot stream to Windows over the child's stdin."""

import json
from pathlib import Path
import signal
import subprocess
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray


def main(topic):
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
    process = subprocess.Popen(["python.exe", "-B", "-u", win_path],
                               stdin=subprocess.PIPE, start_new_session=True)
    layout = None

    def forward(snapshot):
        nonlocal layout
        if layout is None:
            dim, = snapshot.layout.dim
            if snapshot.layout.data_offset or dim.size != dim.stride or dim.size != len(snapshot.data):
                raise ValueError("快照维度无效")
            layout = snapshot.layout
            process.stdin.write((dim.label + "\n").encode("utf-8"))
            node.get_logger().info(f"已收到 {topic} 的状态快照")
        elif layout != snapshot.layout:
            raise ValueError("运行中快照布局发生变化")
        frame = json.dumps(snapshot.data.tolist(), allow_nan=False)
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
    sys.exit(main(sys.argv[1]))
