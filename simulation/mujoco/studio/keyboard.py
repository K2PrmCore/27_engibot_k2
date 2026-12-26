"""Studio's focused keys feed Manager's existing gamepad input slot in WSL."""

import ctypes
import math
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3] /
                       "src/Management/engibot_input/gamepad/tools"))
import gamepad_protocol as pad


KEYS = ("W", "A", "S", "D", "J", "L", "E", "X", "Space", "N1", "N4", "Y")
PREFIX = b"K2_KEYS "
MAX_AGE = 0.15  # shorter than Manager's 200 ms input timeout


def stick(value):
    # Invert Manager's 6% radial deadband for a requested fraction of full travel.
    return round(32767 * (0.06 + 0.94 * value))


def gamepad_state(keys):
    if keys is None:
        return pad.GamepadState()
    if keys.intersection(("X", "Space")):
        return pad.GamepadState(connected=True, buttons=pad.B)
    x = ("D" in keys) - ("A" in keys)
    y = ("W" in keys) - ("S" in keys)
    yaw = ("J" in keys) - ("L" in keys)
    # 3 m/s and 2 rad/s full scale. Diagonals keep the same translation speed.
    fast = "Shift" in keys
    speed = stick(0.6 if fast else 0.3) / max(1, math.hypot(x, y))
    turn = stick(0.8 if fast else 0.5)
    buttons = sum(bit for key, bit in (("E", pad.A), ("N1", pad.DPAD_LEFT),
                                      ("N4", pad.DPAD_UP), ("Y", pad.Y)) if key in keys)
    return pad.GamepadState(connected=True, buttons=buttons, left_stick_x=round(x * speed),
                            left_stick_y=round(y * speed), right_stick_x=yaw * turn)


class KeyboardInput:
    """WSL side. Only Manager can arm the robot or select a control mode."""

    def __init__(self, node):
        from engibot_interfaces.msg import InputState
        self.node = node
        self.message = InputState()
        self.message.source = "gamepad"
        self.message.header.frame_id = "gamepad"
        self.publisher = node.create_publisher(InputState, "/input/gamepad/raw", 1)
        self.sender = pad.GamepadSender(time.monotonic_ns())
        self.last_input = None
        self.e_down = True
        self.enable_until = 0.0
        self.buffer = b""

    def update(self, keys):
        now = time.monotonic()
        # A new press must start at rest. Cover Manager's neutral handover tick
        # and its following 20 ms authorization tick even for a very quick tap.
        if keys is None or keys.intersection(("X", "Space")):
            self.enable_until = 0.0
        elif not self.e_down and keys - {"Shift"} == {"E"}:
            self.enable_until = now + 0.06
        self.e_down = keys is None or "E" in keys
        if keys is not None:
            keys = {"E"} if now < self.enable_until else keys - {"E"}
        packet = self.sender.next_packet(gamepad_state(keys))
        msg = self.message
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.is_online = packet.state.connected
        msg.stream_session = packet.session
        msg.packet_sequence = packet.sequence
        msg.disconnect_seq = packet.disable_seq
        msg.buttons = packet.state.buttons
        msg.left_stick_x = packet.state.left_stick_x
        msg.left_stick_y = packet.state.left_stick_y
        msg.right_stick_x = packet.state.right_stick_x
        self.publisher.publish(msg)
        self.last_input = now if msg.is_online else None

    def poll(self, pipe, sim_time):
        if self.last_input is not None and time.monotonic() - self.last_input > MAX_AGE:
            self.update(None)
        # Handle only the current viewer's stdout. Forward all ordinary Studio logs.
        try:
            self.buffer += os.read(pipe.fileno(), 65536)
        except BlockingIOError:
            pass
        lines = self.buffer.split(b"\n")
        self.buffer = lines.pop()
        for line in lines:
            if not line.startswith(PREFIX):
                sys.stdout.buffer.write(line + b"\n")
                sys.stdout.buffer.flush()
                continue
            stamp, *keys = line[len(PREFIX):].decode("ascii").split()
            # The child's timestamp is the displayed WSL simulation time. Discard
            # buffered key events on a stalled pipe or simulation reset.
            if keys == ["off"] or not 0 <= sim_time - float(stamp) <= MAX_AGE:
                self.update(None)
            else:
                self.update(set(keys))


def keyboard_app(panels):
    """Read only Studio's ImGui keyboard state, never global key presses."""
    from mujoco.studio import app
    from mujoco.studio.dear_imgui import dear_imgui as imgui

    user32 = ctypes.windll.user32
    user32.GetForegroundWindow.restype = ctypes.c_void_p
    user32.GetWindowThreadProcessId.argtypes = (ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong))

    class DrivingApp(app.App):
        last_change = 0.0

        def handle_keyboard_events(self):
            pid = ctypes.c_ulong()
            user32.GetWindowThreadProcessId(user32.GetForegroundWindow(), ctypes.byref(pid))
            io = imgui.GetIO()
            driving = (pid.value == os.getpid() and self.ux_state.camera_index >= 0
                       and not (io.WantCaptureKeyboard or io.KeyAlt or io.KeyCtrl or io.KeySuper)
                       and time.monotonic() - self.last_change < MAX_AGE)
            keys = [key for key in KEYS if imgui.IsKeyDown(getattr(imgui.Key, key))] if driving else []
            # Studio also binds A/D/E/X/J/Space and number keys to scene options.
            if not keys or imgui.IsKeyDown(imgui.Key.Escape):
                super().handle_keyboard_events()
            if not driving or self.ux_state.camera_index < 0:
                keys = ["off"]
            elif io.KeyShift:
                keys.append("Shift")
            frame = f"{self.data.time} {' '.join(keys)}\n".encode("ascii")
            os.write(1, PREFIX + frame)

    return DrivingApp(panels)
