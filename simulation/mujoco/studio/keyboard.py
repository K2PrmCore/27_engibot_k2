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

    def __init__(self, node, recorder=None):
        from engibot_interfaces.msg import InputState
        self.node = node
        self.recorder = recorder
        self.message = InputState()
        self.message.source = "gamepad"
        self.message.header.frame_id = "gamepad"
        self.publisher = node.create_publisher(InputState, "/input/gamepad/raw", 1)
        self.sender = pad.GamepadSender(time.monotonic_ns())
        self.last_input = None
        self.reason = "WAITING"
        self.armed = None
        self.last_manager = None
        self.e_down = True
        self.enable_until = 0.0
        self.buffer = b""

    def report_manager(self, armed):
        self.armed = armed
        self.last_manager = time.monotonic()

    def status(self):
        now = time.monotonic()
        reason = self.reason
        if self.last_input is not None and now - self.last_input > MAX_AGE:
            reason = "TIMEOUT"
        fresh = self.last_manager is not None and now - self.last_manager <= 0.2
        return reason, self.armed if fresh else None

    def update(self, keys, reason="OFFLINE"):
        now = time.monotonic()
        self.reason = reason if keys is None else ""
        if self.recorder:
            self.recorder.keyboard(keys, self.reason)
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
            self.update(None, "TIMEOUT")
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
            if keys[:1] == ["off"]:
                self.update(None, keys[1] if len(keys) > 1 else "OFFLINE")
            elif not 0 <= sim_time - float(stamp) <= MAX_AGE:
                self.update(None, "DELAY")
            else:
                self.update(set(keys))


def input_blocker(focused, io, ui_busy, age):
    if not focused:
        return "FOCUS"
    if age >= MAX_AGE:
        return "STREAM"
    if ui_busy:
        return "UI"
    if io.KeyAlt or io.KeyCtrl or io.KeySuper:
        return "MODIFIER"
    return ""


def hud_labels(reason, armed):
    hints = {
        "FOCUS": "Focus Studio",
        "STREAM": "Waiting for simulation",
        "UI": "Close menu or finish editing",
        "MODIFIER": "Release Ctrl / Alt / Win",
        "DELAY": "Input delayed",
        "TIMEOUT": "Input timed out",
        "WAITING": "Waiting for keyboard",
    }
    if armed is None:
        mode, hint = "UNKNOWN", "Waiting for Manager"
    elif armed:
        mode, hint = "ARMED", "X / Space  Disarm"
    else:
        mode, hint = "DISARMED", "E  Arm"
    return ("OFFLINE" if reason else "ONLINE", mode, hints.get(reason, reason or hint))


def draw_hud(imgui, reason, armed):
    # A foreground draw list cannot steal focus or capture clicks from the scene.
    keyboard, manager, hint = hud_labels(reason, armed)
    draw = imgui.GetForegroundDrawList()
    point = imgui.Vec2
    scale = imgui.GetFontSize()
    green, amber, grey = 0xFFAAEB69, 0xFF66C5FF, 0xFFE5D7C8
    items = [("Keyboard", grey), (keyboard, amber if reason else green),
             ("Manager", grey), (manager, green if armed else amber)]
    display = imgui.GetIO().DisplaySize
    gap = scale * 0.60
    width = sum(imgui.CalcTextSize(label).x + gap for label, _ in items) + 2 * gap
    hint_width = imgui.CalcTextSize(hint).x + 2 * gap
    if width + hint_width < display.x - 2 * gap:
        items.append((hint, 0xFFFDFBF9))
        width += hint_width
    x = max(0, (display.x - width) / 2)
    y = display.y - imgui.GetFrameHeight() - 3 * scale
    draw.AddRectFilled(point(x, y), point(x + width, y + scale * 2.2),
                       0xEC241A11, scale * 0.5)
    x += gap
    for i, (label, color) in enumerate(items):
        if i in (2, 4):
            x += gap
            draw.AddLine(point(x - gap, y + gap), point(x - gap, y + scale + gap), 0x807F7368)
        draw.AddText(point(x, y + gap), color, label)
        x += imgui.CalcTextSize(label).x + gap


def studio_key_presses():
    """Keep taps that start and finish between two frames of our Studio window."""
    from ctypes import WINFUNCTYPE, c_uint, c_void_p, c_size_t, c_ssize_t

    comctl = ctypes.windll.comctl32
    args = (c_void_p, c_uint, c_size_t, c_ssize_t)
    callback = WINFUNCTYPE(c_ssize_t, *args, c_size_t, c_size_t)
    comctl.DefSubclassProc.argtypes = args
    comctl.DefSubclassProc.restype = c_ssize_t
    comctl.SetWindowSubclass.argtypes = (c_void_p, callback, c_size_t, c_size_t)
    comctl.RemoveWindowSubclass.argtypes = (c_void_p, callback, c_size_t)
    bindings = {ord(key): key for key in KEYS if len(key) == 1}
    bindings.update({0x20: "Space", ord("1"): "N1", ord("4"): "N4"})
    pressed = set()

    @callback
    def events(hwnd, msg, vk, flags, index, _):
        if msg == 0x0100 and vk in bindings and not flags & (1 << 30):  # WM_KEYDOWN
            pressed.add(bindings[vk])
        elif msg == 0x0008:  # WM_KILLFOCUS
            pressed.clear()
        elif msg == 0x0082:  # WM_NCDESTROY
            comctl.RemoveWindowSubclass(hwnd, events, index)
        return comctl.DefSubclassProc(hwnd, msg, vk, flags)

    def change_window(previous, window):
        pressed.clear()
        if previous:
            comctl.RemoveWindowSubclass(previous, events, 1)
        if window and not comctl.SetWindowSubclass(window, events, 1, 0):
            raise RuntimeError("无法接收 Studio 窗口按键")

    return pressed, change_window


def keyboard_app(panels, stream):
    """Read only the foreground Studio window's driving keys."""
    from mujoco.studio import app
    from mujoco.studio.app import inputs
    from mujoco.studio.dear_imgui import dear_imgui as imgui

    user32 = ctypes.windll.user32
    user32.GetForegroundWindow.restype = ctypes.c_void_p
    user32.GetWindowThreadProcessId.argtypes = (ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong))
    associate = ctypes.windll.imm32.ImmAssociateContext
    associate.argtypes = (ctypes.c_void_p, ctypes.c_void_p)
    associate.restype = ctypes.c_void_p
    pressed, change_window = studio_key_presses()

    class DrivingApp(app.App):
        last_change = 0.0
        blocker = "STREAM"
        driving_window = None
        previous_ime = None

        def set_driving_window(self, window):
            # A composing IME can consume E/W before they reach Studio's key events.
            # Detach only for this window, restoring its context for text input.
            if window == self.driving_window:
                return
            if self.driving_window and self.previous_ime:
                associate(self.driving_window, self.previous_ime)
            change_window(self.driving_window, window)
            self.driving_window = window
            self.previous_ime = associate(window, None) if window else None

        def build_gui(self):
            super().build_gui()
            reason, armed = stream.keyboard_status
            if time.monotonic() - self.last_change >= MAX_AGE:
                armed, reason = None, "STREAM"
            draw_hud(imgui, self.blocker or reason, armed)

        def handle_keyboard_events(self):
            pid = ctypes.c_ulong()
            window = user32.GetForegroundWindow()
            user32.GetWindowThreadProcessId(window, ctypes.byref(pid))
            io = imgui.GetIO()
            # Navigation focus alone can set WantCaptureKeyboard on an idle viewport.
            ui_busy = (io.WantCaptureKeyboard and imgui.IsAnyItemActive()
                       or imgui.IsPopupOpen("", int(imgui.PopupFlags.AnyPopup)))
            self.blocker = input_blocker(pid.value == os.getpid(), io, ui_busy,
                                         time.monotonic() - self.last_change)
            self.set_driving_window(window if not self.blocker else None)
            keys = [] if self.blocker else [
                key for key in KEYS if key in pressed or imgui.IsKeyDown(getattr(imgui.Key, key))]
            pressed.clear()
            if keys:
                # Reserve driving keys in every view, including Studio's WASD fly camera.
                inputs.handle_camera_select_keyboard_events(self.model, self.viewer.camera, self.ux_state)
            else:
                super().handle_keyboard_events()
            if self.blocker:
                keys = ["off", self.blocker]
            elif io.KeyShift:
                keys.append("Shift")
            frame = f"{self.data.time} {' '.join(keys)}\n".encode("ascii")
            os.write(1, PREFIX + frame)

    return DrivingApp(panels)
