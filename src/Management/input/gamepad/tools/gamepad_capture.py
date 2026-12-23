"""Windows XInput raw gamepad capture -> 100 Hz unicast UDP to WSL gamepad_input.

Standard library only. Run with Windows Python through the WSL shared path, e.g.
  python \\\\wsl.localhost\\Ubuntu-22.04\\home\\k2tok3\\myk\\27_engibot_k2\\src\\Management\\input\\gamepad\\tools\\gamepad_capture.py

Address usage:
  * Mirrored WSL networking: target 127.0.0.1 (default) and gamepad_input
    bind_address 127.0.0.1 work directly.
  * Default WSL NAT networking: localhost UDP is not forwarded to WSL. Start
    gamepad_input with bind_address set to the WSL private IPv4 from
    `wsl.exe -d Ubuntu-22.04 -u k2tok3 hostname -I`, and pass that same address
    to --target. Optionally pass --target only; public/multicast/broadcast and
    unspecified targets are rejected.
"""

import argparse
import ctypes
from ctypes import wintypes
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gamepad_protocol import (  # noqa: E402
    FRAME_SIZE,
    GamepadSender,
    GamepadState,
    MAX_CONTROLLER_INDEX,
    encode_packet,
    is_local_ipv4_literal,
)


class XINPUT_GAMEPAD(ctypes.Structure):
    _fields_ = [
        ("wButtons", wintypes.WORD),
        ("bLeftTrigger", wintypes.BYTE),
        ("bRightTrigger", wintypes.BYTE),
        ("sThumbLX", wintypes.SHORT),
        ("sThumbLY", wintypes.SHORT),
        ("sThumbRX", wintypes.SHORT),
        ("sThumbRY", wintypes.SHORT),
    ]


class XINPUT_STATE(ctypes.Structure):
    _fields_ = [
        ("dwPacketNumber", wintypes.DWORD),
        ("Gamepad", XINPUT_GAMEPAD),
    ]


def load_xinput_get_state():
    win_dll = getattr(ctypes, "WinDLL", None)
    if win_dll is None:
        raise RuntimeError("XInput 采集需要使用 Windows Python")
    errors = []
    for name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
        try:
            library = win_dll(name)
            function = library.XInputGetState
            function.argtypes = [wintypes.DWORD, ctypes.POINTER(XINPUT_STATE)]
            function.restype = wintypes.DWORD
            return function
        except (OSError, AttributeError) as error:
            errors.append(f"{name}: {error}")
    raise RuntimeError("XInputGetState 不可用：" + "; ".join(errors))


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Capture Windows XInput raw state and send versioned UDP frames at 100 Hz.")
    parser.add_argument(
        "--target", default="127.0.0.1",
        help="local/private IPv4 target: 127.0.0.1 for mirrored WSL, or the "
             "WSL NAT private IPv4 from `wsl.exe -d Ubuntu-22.04 hostname -I`")
    parser.add_argument("--port", type=int, default=9876, help="UDP port (default 9876)")
    parser.add_argument(
        "--controller", type=int, default=0,
        help=f"XInput controller index 0..{MAX_CONTROLLER_INDEX} (default 0)")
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


def read_state(get_state, controller):
    state = XINPUT_STATE()
    result = get_state(controller, ctypes.byref(state))
    if result != 0:
        return False, GamepadState(connected=False, controller=controller)
    gamepad = state.Gamepad
    return True, GamepadState(
        connected=True,
        controller=controller,
        buttons=int(gamepad.wButtons),
        left_trigger=int(gamepad.bLeftTrigger),
        right_trigger=int(gamepad.bRightTrigger),
        left_stick_x=int(gamepad.sThumbLX),
        left_stick_y=int(gamepad.sThumbLY),
        right_stick_x=int(gamepad.sThumbRX),
        right_stick_y=int(gamepad.sThumbRY),
    )


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    get_state = load_xinput_get_state()
    if ctypes.sizeof(XINPUT_STATE) != 16:
        raise RuntimeError("XINPUT_STATE 内存布局不符合预期")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    session = time.time_ns() & 0xFFFFFFFFFFFFFFFF
    if session == 0:
        session = 1
    sender = GamepadSender(session=session, controller=args.controller)
    period = 1.0 / args.rate
    next_deadline = time.perf_counter()
    last_connected = None
    last_error_at = 0.0
    print(
        f"gamepad_capture：controller={args.controller} -> udp://{args.target}:{args.port} "
        f"rate={args.rate:g} Hz session={session} frame={FRAME_SIZE}B；按 Ctrl+C 停止",
        flush=True)
    try:
        while True:
            connected, state = read_state(get_state, args.controller)
            if connected != last_connected:
                print(
                    "手柄已连接" if connected else "手柄已断开",
                    flush=True)
                last_connected = connected
            packet = sender.next_packet(state)
            try:
                sock.sendto(encode_packet(packet), (args.target, args.port))
            except ValueError:
                raise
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
        try:
            final_state = GamepadState(connected=False, controller=args.controller)
            sock.sendto(
                encode_packet(sender.next_packet(final_state)),
                (args.target, args.port))
        except OSError:
            pass
        sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
