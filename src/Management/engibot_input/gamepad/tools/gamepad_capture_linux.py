"""Linux joydev gamepad capture -> EGPB UDP 到本机 gamepad_input（接收器直插板子场景）。

标准库 only。手柄 2.4G 接收器（如北通 A2 XINPUT）插在本机 USB 口时，内核 xpad
驱动会生成 /dev/input/js0；本工具把 joydev 事件映射成 gamepad_protocol 定义的
EGPB v2 帧，按固定频率单播 UDP，喂给本机 gamepad_input 节点：
  python3 gamepad_capture_linux.py                          # /dev/input/js0 -> 127.0.0.1:9876
  python3 gamepad_capture_linux.py --device /dev/input/js1 --target 192.168.127.10 --port 9876

轴/键映射（xpad 驱动的 joydev 顺序，与 jstest 输出一致）：
  轴 0/1=左摇杆 XY，轴 2=左扳机(Z)，轴 3/4=右摇杆 XY，轴 5=右扳机(Rz)，轴 6/7=十字键
  键 0..7=A B X Y LB RB Back Start；键 8=Mode（XInput 徽标保留位，协议 KNOWN_BUTTONS
  不收，丢弃）；键 9/10=左/右摇杆键。扳机静止 -32767、满扣 +32767，线性映射 0..255。

已知限制：xpad 无线接收器在手柄关机时不上报 joydev 事件，帧会保持最后状态；
只有接收器拔出或本工具被杀时才会转发 connected=False。gamepad_input 的 timeout
只覆盖帧停发（拔接收器/杀本工具）场景。
"""

import argparse
import errno
import os
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gamepad_protocol import (  # noqa: E402
    A,
    B,
    BACK,
    DPAD_DOWN,
    DPAD_LEFT,
    DPAD_RIGHT,
    DPAD_UP,
    FRAME_SIZE,
    GamepadSender,
    GamepadState,
    LEFT_SHOULDER,
    LEFT_THUMB,
    MAX_CONTROLLER_INDEX,
    RIGHT_SHOULDER,
    RIGHT_THUMB,
    START,
    X,
    Y,
    encode_packet,
    is_local_ipv4_literal,
)

JS_EVENT_FMT = struct.Struct("<IhBB")  # time u32, value i16, type u8, number u8
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

# xpad 驱动 joydev 轴序：X, Y, Z(LT), Rx, Ry, Rz(RT), Hat0X, Hat0Y
AXIS_LT = 2
AXIS_RT = 5
AXIS_HAT_X = 6
AXIS_HAT_Y = 7

# xpad 驱动 joydev 键序：A, B, X, Y, LB, RB, Back(Select), Start, Mode, LS, RS
BUTTON_MASK_BY_INDEX = {
    0: A,
    1: B,
    2: X,
    3: Y,
    4: LEFT_SHOULDER,
    5: RIGHT_SHOULDER,
    6: BACK,
    7: START,
    9: LEFT_THUMB,
    10: RIGHT_THUMB,
}


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Capture Linux joydev state and send versioned EGPB UDP frames at 100 Hz.")
    parser.add_argument(
        "--device", default="/dev/input/js0",
        help="joydev 设备路径（默认 /dev/input/js0）")
    parser.add_argument(
        "--target", default="127.0.0.1",
        help="local/private IPv4 目标：接收器直插板子时默认 127.0.0.1 给本机 gamepad_input")
    parser.add_argument("--port", type=int, default=9876, help="UDP port (default 9876)")
    parser.add_argument(
        "--controller", type=int, default=0,
        help=f"XInput controller index 0..{MAX_CONTROLLER_INDEX}（协议字段，默认 0）")
    parser.add_argument(
        "--rate", type=float, default=100.0,
        help="packets per second (default 100 Hz)")
    args = parser.parse_args(argv)
    if not is_local_ipv4_literal(args.target):
        parser.error(
            "--target 必须是回环/私有/链路本地 IPv4 地址，"
            "不能是公网、组播、广播或未指定地址")
    if not 1 <= args.port <= 65535:
        parser.error("--port 必须在 1..65535 内")
    if not 0 <= args.controller <= MAX_CONTROLLER_INDEX:
        parser.error(f"--controller 必须在 0..{MAX_CONTROLLER_INDEX} 内")
    if not (0.0 < args.rate <= 1000.0):
        parser.error("--rate 必须在 (0, 1000] 内")
    return args


def open_device(device):
    """打开 joydev 设备为非阻塞 fd；失败返回 None。"""
    try:
        return os.open(device, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as error:
        if error.errno not in (errno.ENOENT, errno.EACCES, errno.ENODEV):
            print(f"打开 {device} 失败：{error}", file=sys.stderr, flush=True)
        return None


def trigger_to_byte(value):
    """joydev 扳机 -32767..32767 -> XInput 0..255。"""
    clamped = max(-32767, min(32767, value))
    return round((clamped + 32767) * 255.0 / 65534.0)


def stick_to_int16(value):
    return max(-32768, min(32767, value))


class JoydevState:
    """累积 joydev 事件得到的 XInput 布局状态。"""

    def __init__(self, controller):
        self.controller = controller
        self.buttons = 0
        self.left_trigger = 0
        self.right_trigger = 0
        self.left_stick_x = 0
        self.left_stick_y = 0
        self.right_stick_x = 0
        self.right_stick_y = 0

    def apply_event(self, event_type, number, value):
        if event_type & JS_EVENT_BUTTON:
            mask = BUTTON_MASK_BY_INDEX.get(number)
            if mask is not None:
                if value:
                    self.buttons |= mask
                else:
                    self.buttons &= ~mask
        elif event_type & JS_EVENT_AXIS:
            if number == AXIS_LT:
                self.left_trigger = trigger_to_byte(value)
            elif number == AXIS_RT:
                self.right_trigger = trigger_to_byte(value)
            elif number == AXIS_HAT_X:
                self.buttons &= ~(DPAD_LEFT | DPAD_RIGHT)
                if value < 0:
                    self.buttons |= DPAD_LEFT
                elif value > 0:
                    self.buttons |= DPAD_RIGHT
            elif number == AXIS_HAT_Y:
                self.buttons &= ~(DPAD_UP | DPAD_DOWN)
                if value < 0:
                    self.buttons |= DPAD_UP
                elif value > 0:
                    self.buttons |= DPAD_DOWN
            else:
                stick = stick_to_int16(value)
                if number == 0:
                    self.left_stick_x = stick
                elif number == 1:
                    self.left_stick_y = stick
                elif number == 3:
                    self.right_stick_x = stick
                elif number == 4:
                    self.right_stick_y = stick

    def to_state(self, connected):
        return GamepadState(
            connected=connected,
            controller=self.controller,
            buttons=self.buttons,
            left_trigger=self.left_trigger,
            right_trigger=self.right_trigger,
            left_stick_x=self.left_stick_x,
            left_stick_y=self.left_stick_y,
            right_stick_x=self.right_stick_x,
            right_stick_y=self.right_stick_y,
        )


def drain_events(fd, joydev):
    """读空当前事件队列；返回 fd 是否仍然有效。"""
    while True:
        try:
            data = os.read(fd, JS_EVENT_FMT.size)
        except BlockingIOError:
            return True
        except OSError as error:
            if error.errno in (errno.ENODEV, errno.ENOENT, errno.EIO):
                return False
            print(f"读取 {error}", file=sys.stderr, flush=True)
            return False
        if len(data) < JS_EVENT_FMT.size:
            return False
        _, value, event_type, number = JS_EVENT_FMT.unpack(data)
        joydev.apply_event(event_type, number, value)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    session = time.time_ns() & 0xFFFFFFFFFFFFFFFF
    if session == 0:
        session = 1
    sender = GamepadSender(session=session, controller=args.controller)
    joydev = JoydevState(controller=args.controller)
    period = 1.0 / args.rate
    reopen_interval = 0.5
    next_deadline = time.perf_counter()
    fd = open_device(args.device)
    last_error_at = 0.0
    print(
        f"gamepad_capture_linux：{args.device} -> udp://{args.target}:{args.port} "
        f"rate={args.rate:g} Hz session={session} frame={FRAME_SIZE}B；按 Ctrl+C 停止",
        flush=True)
    if fd is None:
        print("手柄设备暂不可用，等待出现…", flush=True)
    else:
        print("手柄设备已打开", flush=True)
    next_reopen = time.monotonic() + reopen_interval
    try:
        while True:
            if fd is None:
                if time.monotonic() >= next_reopen:
                    fd = open_device(args.device)
                    if fd is not None:
                        print("手柄设备已打开", flush=True)
                    next_reopen = time.monotonic() + reopen_interval
            elif not drain_events(fd, joydev):
                os.close(fd)
                fd = None
                next_reopen = time.monotonic() + reopen_interval
                print("手柄设备已移除", flush=True)
            connected = fd is not None
            packet = sender.next_packet(joydev.to_state(connected))
            try:
                sock.sendto(encode_packet(packet), (args.target, args.port))
            except OSError as error:
                now = time.monotonic()
                if now - last_error_at >= 1.0:
                    print(f"发送错误：{error}", file=sys.stderr, flush=True)
                    last_error_at = now
            next_deadline += period
            now = time.perf_counter()
            if next_deadline < now - period:
                next_deadline = now + period
            delay = next_deadline - now
            if delay > 0.0:
                time.sleep(delay)
    except KeyboardInterrupt:
        pass
    finally:
        if fd is not None:
            os.close(fd)
        try:
            sock.sendto(
                encode_packet(sender.next_packet(
                    JoydevState(args.controller).to_state(False))),
                (args.target, args.port))
        except OSError:
            pass
        sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
