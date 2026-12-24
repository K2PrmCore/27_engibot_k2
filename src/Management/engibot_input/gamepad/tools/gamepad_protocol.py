"""Versioned XInput gamepad UDP frame codec and sender state shared by capture and offline checks."""

from dataclasses import dataclass
import ipaddress
import struct
import zlib


MAGIC = b"EGPB"
VERSION = 2
FRAME_SIZE = 48
FLAG_CONNECTED = 0x01
MAX_CONTROLLER_INDEX = 3

DPAD_UP = 1 << 0
DPAD_DOWN = 1 << 1
DPAD_LEFT = 1 << 2
DPAD_RIGHT = 1 << 3
START = 1 << 4
BACK = 1 << 5
LEFT_THUMB = 1 << 6
RIGHT_THUMB = 1 << 7
LEFT_SHOULDER = 1 << 8
RIGHT_SHOULDER = 1 << 9
A = 1 << 12
B = 1 << 13
X = 1 << 14
Y = 1 << 15
KNOWN_BUTTONS = (
    DPAD_UP | DPAD_DOWN | DPAD_LEFT | DPAD_RIGHT |
    START | BACK | LEFT_THUMB | RIGHT_THUMB |
    LEFT_SHOULDER | RIGHT_SHOULDER | A | B | X | Y
)

_PAYLOAD_FORMAT = "<4sBBBBQQQHBBhhhh"
_PAYLOAD_SIZE = struct.calcsize(_PAYLOAD_FORMAT)
assert _PAYLOAD_SIZE == FRAME_SIZE - 4


@dataclass(frozen=True)
class GamepadState:
    connected: bool = False
    controller: int = 0
    buttons: int = 0
    left_trigger: int = 0
    right_trigger: int = 0
    left_stick_x: int = 0
    left_stick_y: int = 0
    right_stick_x: int = 0
    right_stick_y: int = 0


@dataclass(frozen=True)
class GamepadPacket:
    session: int
    sequence: int
    disable_seq: int
    state: GamepadState


def _validate_common(session, sequence, disable_seq, state):
    if not (0 <= session <= 0xFFFFFFFFFFFFFFFF) or session == 0:
        raise ValueError("session 必须是非零 uint64")
    if not (0 <= sequence <= 0xFFFFFFFFFFFFFFFF) or sequence == 0:
        raise ValueError("sequence 必须是非零 uint64")
    if not (0 <= disable_seq <= 0xFFFFFFFFFFFFFFFF):
        raise ValueError("disable_seq 必须是 uint64")
    if not (0 <= state.controller <= MAX_CONTROLLER_INDEX):
        raise ValueError("controller 必须在 0..3 内")
    if not (0 <= state.buttons <= 0xFFFF) or (state.buttons & ~KNOWN_BUTTONS):
        raise ValueError("buttons 包含保留位")
    if not (0 <= state.left_trigger <= 255 and 0 <= state.right_trigger <= 255):
        raise ValueError("trigger 必须在 0..255 内")
    for name in ("left_stick_x", "left_stick_y", "right_stick_x", "right_stick_y"):
        value = getattr(state, name)
        if not (-32768 <= value <= 32767):
            raise ValueError(f"{name} 必须是 int16")


def encode_packet(packet):
    state = packet.state
    _validate_common(packet.session, packet.sequence, packet.disable_seq, state)
    flags = FLAG_CONNECTED if state.connected else 0
    payload = struct.pack(
        _PAYLOAD_FORMAT,
        MAGIC,
        VERSION,
        flags,
        state.controller,
        0,
        packet.session,
        packet.sequence,
        packet.disable_seq,
        state.buttons,
        state.left_trigger,
        state.right_trigger,
        state.left_stick_x,
        state.left_stick_y,
        state.right_stick_x,
        state.right_stick_y,
    )
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    return payload + struct.pack("<I", crc)


def decode_packet(data):
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise ValueError("frame 必须是 bytes")
    frame = bytes(data)
    if len(frame) != FRAME_SIZE:
        raise ValueError("frame 大小必须为 48 字节")
    payload = frame[: _PAYLOAD_SIZE]
    (magic, version, flags, controller, reserved, session, sequence,
     disable_seq, buttons, left_trigger, right_trigger, left_x, left_y,
     right_x, right_y) = struct.unpack(_PAYLOAD_FORMAT, payload)
    crc = struct.unpack("<I", frame[_PAYLOAD_SIZE:])[0]
    if crc != (zlib.crc32(payload) & 0xFFFFFFFF):
        raise ValueError("CRC32 不匹配")
    if magic != MAGIC:
        raise ValueError("magic 不正确")
    if version != VERSION:
        raise ValueError("不支持的版本")
    if flags & ~FLAG_CONNECTED:
        raise ValueError("设置了保留 flags")
    if controller > MAX_CONTROLLER_INDEX:
        raise ValueError("controller 索引超出范围")
    if reserved != 0:
        raise ValueError("保留字节必须为零")
    state = GamepadState(
        connected=bool(flags & FLAG_CONNECTED),
        controller=controller,
        buttons=buttons,
        left_trigger=left_trigger,
        right_trigger=right_trigger,
        left_stick_x=left_x,
        left_stick_y=left_y,
        right_stick_x=right_x,
        right_stick_y=right_y,
    )
    _validate_common(session, sequence, disable_seq, state)
    return GamepadPacket(
        session=session, sequence=sequence, disable_seq=disable_seq, state=state)


class GamepadSender:
    """Sender event memory shared by the gamepad capture tools and offline tests.

    Increments disable_seq once on each connected B press edge and once on each
    connected -> disconnected transition. The counter is copied into every
    later frame (including after B release and after quick reconnect), so one
    lost UDP/ROS frame cannot erase a disable event. Startup/reconnect frame
    state baselines B without replaying a stale press; disable_seq is persisted
    only for events observed during this sender session.
    """

    def __init__(self, session, controller=0):
        if not (0 <= session <= 0xFFFFFFFFFFFFFFFF) or session == 0:
            raise ValueError("session 必须是非零 uint64")
        if not (0 <= controller <= MAX_CONTROLLER_INDEX):
            raise ValueError("controller 必须在 0..3 内")
        self.session = session
        self.controller = controller
        self.sequence = 0
        self.disable_seq = 0
        self._prev_connected = None
        self._prev_b = False

    def _bump_disable(self):
        self.disable_seq = (self.disable_seq + 1) & 0xFFFFFFFFFFFFFFFF
        if self.disable_seq == 0:
            self.disable_seq = 1

    def next_packet(self, state):
        connected = bool(state.connected)
        if connected:
            buttons = state.buttons
            left_trigger = state.left_trigger
            right_trigger = state.right_trigger
            left_x = state.left_stick_x
            left_y = state.left_stick_y
            right_x = state.right_stick_x
            right_y = state.right_stick_y
        else:
            buttons = 0
            left_trigger = 0
            right_trigger = 0
            left_x = left_y = right_x = right_y = 0

        if self._prev_connected is None:
            self._prev_connected = connected
            self._prev_b = connected and bool(buttons & B)
        elif self._prev_connected and not connected:
            self._bump_disable()
            self._prev_connected = False
            self._prev_b = False
        elif not self._prev_connected and connected:
            self._prev_connected = True
            self._prev_b = bool(buttons & B)
        else:
            b_now = bool(buttons & B)
            if b_now and not self._prev_b:
                self._bump_disable()
            self._prev_b = b_now

        self.sequence = (self.sequence + 1) & 0xFFFFFFFFFFFFFFFF
        if self.sequence == 0:
            self.sequence = 1
        output_state = GamepadState(
            connected=connected,
            controller=self.controller,
            buttons=buttons,
            left_trigger=left_trigger,
            right_trigger=right_trigger,
            left_stick_x=left_x,
            left_stick_y=left_y,
            right_stick_x=right_x,
            right_stick_y=right_y,
        )
        return GamepadPacket(
            session=self.session,
            sequence=self.sequence,
            disable_seq=self.disable_seq,
            state=output_state,
        )


def is_local_ipv4_literal(text):
    try:
        address = ipaddress.ip_address(text)
    except ValueError:
        return False
    if not isinstance(address, ipaddress.IPv4Address):
        return False
    if address.is_unspecified or address.is_multicast or address.is_reserved:
        return False
    return address.is_loopback or address.is_private or address.is_link_local
