"""输入端独立监视器：订阅 /input/gamepad/raw（InputState），单行实时刷新。

用法（需 source install/setup.bash）：
  python3 gamepad_monitor.py                       # 默认话题 /input/gamepad/raw
  python3 gamepad_monitor.py --topic /input/et08/raw

显示内容：is_online、packet_sequence、disconnect_seq、四个扳机/摇杆原始值、
按下的按钮名列表、stream_session、距上一帧的时延。仅读取，不发布任何控制命令。
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from engibot_interfaces.msg import InputState

BUTTON_BITS = (
    (1 << 0, "十字上"),
    (1 << 1, "十字下"),
    (1 << 2, "十字左"),
    (1 << 3, "十字右"),
    (1 << 4, "Start"),
    (1 << 5, "Back"),
    (1 << 6, "LS"),
    (1 << 7, "RS"),
    (1 << 8, "LB"),
    (1 << 9, "RB"),
    (1 << 12, "A"),
    (1 << 13, "B"),
    (1 << 14, "X"),
    (1 << 15, "Y"),
)

RESET = "\x1b[0m"
DIM = "\x1b[2m"
GREEN = "\x1b[32m"
RED = "\x1b[31m"


def button_names(buttons):
    return [name for bit, name in BUTTON_BITS if buttons & bit]


def stick_bar(value, width=9):
    """-32767..32767 的水平条，中点为零位。"""
    clamped = max(-32767, min(32767, value))
    filled = round(abs(clamped) * (width / 2) / 32767.0)
    left = f"{DIM}{'·' * filled}{RESET}" if clamped < 0 else f"{DIM}{'·' * (width // 2)}{RESET}"
    right = f"{DIM}{'·' * filled}{RESET}" if clamped > 0 else f"{DIM}{'·' * (width - width // 2)}{RESET}"
    return f"{left}|{right}"


class GamepadMonitor(Node):
    def __init__(self, topic):
        super().__init__("gamepad_monitor")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.subscription = self.create_subscription(InputState, topic, self.on_state, qos)
        self.last_seq = None
        self.last_msg_time = None
        self.msg_count = 0
        self.rate_count = 0
        self.rate_window_start = time.monotonic()
        self.rate_hz = 0.0
        self.get_logger().info(f"监视 {topic}（Ctrl+C 退出）")

    def on_state(self, msg):
        self.msg_count += 1
        self.rate_count += 1
        now = time.monotonic()
        if now - self.rate_window_start >= 1.0:
            self.rate_hz = self.rate_count / (now - self.rate_window_start)
            self.rate_count = 0
            self.rate_window_start = now
        age = "—" if self.last_msg_time is None else f"{(time.monotonic() - self.last_msg_time) * 1000:.0f}"
        self.last_msg_time = now
        online = msg.is_online
        color = GREEN if online else RED
        status = "在线" if online else "离线"
        names = button_names(msg.buttons)
        buttons = "+".join(names) if names else "-"
        line = (
            f"\r{color}[{status}]{RESET} "
            f"seq={msg.packet_sequence:<8} dis={msg.disconnect_seq:<3} "
            f"LT{msg.left_trigger:>4} RT{msg.right_trigger:>4} "
            f"LX{msg.left_stick_x:>7} LY{msg.left_stick_y:>7} "
            f"RX{msg.right_stick_x:>7} RY{msg.right_stick_y:>7} "
            f"[{buttons:<22}] "
            f"{self.rate_hz:>5.1f}Hz 上帧间隔{age}ms sess={msg.stream_session & 0xFFFF:<5}"
        )
        sys.stdout.write(line + "\x1b[K")
        sys.stdout.flush()
        self.last_seq = msg.packet_sequence


def main(argv=None):
    parser = argparse.ArgumentParser(description="InputState 单行实时监视器")
    parser.add_argument("--topic", default="/input/gamepad/raw", help="InputState 话题")
    args = parser.parse_args(argv)
    rclpy.init()
    node = GamepadMonitor(args.topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\n")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
