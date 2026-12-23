"""Offline, no-hardware, no-network checks for gamepad protocol, mapping and arbitration.

Run: python3 -B src/Management/input/gamepad/tools/check_gamepad_offline.py
It validates the Python frame codec and mirrors the agreed manager mapping and
gamepad/ET08 arbitration rules. Fixed protocol frames and behavior cases cover
the checks; the C++ implementation is verified by the gtest sources when built.
"""

import math
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gamepad_protocol as gp  # noqa: E402


PROJECT = Path(__file__).resolve().parents[5]
INPUT_MSG = PROJECT / "src/RosInterface/input_interface/msg/GamepadInput.msg"
ET08_INPUT_MSG = PROJECT / "src/RosInterface/input_interface/msg/Et08Input.msg"
OPERATOR_COMMAND_MSG = (
    PROJECT / "src/RosInterface/input_interface/msg/OperatorCommand.msg")
ENABLE_COMMAND_MSG = (
    PROJECT / "src/RosInterface/input_interface/msg/EnableCommand.msg")
EPOCH_KEYS = ("swerve_epoch", "gimbal_epoch", "arm_epoch", "gantry_epoch")
MAX_EPOCH = (1 << 53) - 1

DEADBAND = 0.06
CHASSIS_MAX = 3.0
ARM_MAX = 0.2
GIMBAL_MAX = 2.0
ARM_ANGULAR_MAX = 0.5
SOURCE_TIMEOUT_MS = 200
IDLE_TIMEOUT_S = 0.5

ARM_TELEOP = 2


def close(a, b, tol=1e-9):
    return math.isclose(a, b, rel_tol=0.0, abs_tol=tol)


def epochs_of(out):
    return tuple(out[key] for key in EPOCH_KEYS)


def epochs_zero(out):
    return all(out[key] == 0 for key in EPOCH_KEYS)


def epochs_nonzero(out):
    # Legacy swerve/gimbal/arm states; gantry stays unselected in these cases.
    return (all(out[key] > 0 for key in EPOCH_KEYS[:3]) and
            out["gantry_epoch"] == 0)


def epochs_newer(out, older):
    if older[3] == 0:
        return (all(out[key] > value for key, value in zip(EPOCH_KEYS[:3], older[:3])) and
                out["gantry_epoch"] == 0)
    return all(out[key] > value for key, value in zip(EPOCH_KEYS, older))


def normalize_axis(raw):
    return max(-1.0, min(1.0, raw / 32767.0))


def normalize_stick(raw_x, raw_y):
    x = normalize_axis(raw_x)
    y = normalize_axis(raw_y)
    magnitude = math.hypot(x, y)
    if magnitude <= DEADBAND or magnitude <= 0.0:
        return 0.0, 0.0
    scaled = min(1.0, (magnitude - DEADBAND) / (1.0 - DEADBAND))
    return x / magnitude * scaled, y / magnitude * scaled


def normalize_trigger(raw):
    return max(0.0, min(1.0, raw / 255.0))


def make_state(
    connected=True, controller=0, buttons=0, left_trigger=0, right_trigger=0,
    left_stick_x=0, left_stick_y=0, right_stick_x=0, right_stick_y=0):
    return gp.GamepadState(
        connected=connected, controller=controller, buttons=buttons,
        left_trigger=left_trigger, right_trigger=right_trigger,
        left_stick_x=left_stick_x, left_stick_y=left_stick_y,
        right_stick_x=right_stick_x, right_stick_y=right_stick_y)


def map_gamepad(state, zero_motion=False):
    out = {
        "source": "gamepad",
        "swerve_manual_control": True,
        "gimbal_manual_control": True,
        "arm_manual_control": True,
        "gantry_manual_control": False,
        "arm_mode": ARM_TELEOP,
        "chassis_vx": 0.0, "chassis_vy": 0.0, "chassis_wz": 0.0,
        "arm_vx": 0.0, "arm_vy": 0.0, "arm_vz": 0.0,
        "arm_wx": 0.0, "arm_wy": 0.0, "arm_wz": 0.0,
        "gimbal_yaw_rate": 0.0,
        "gantry_vx_ratio": 0.0, "gantry_vy_ratio": 0.0,
    }
    if not state.connected or zero_motion:
        return out
    lx, ly = normalize_stick(state.left_stick_x, state.left_stick_y)
    rx, ry = normalize_stick(state.right_stick_x, state.right_stick_y)
    out["chassis_wz"] = 2.0 * (bool(state.buttons & gp.LEFT_THUMB) -
                               bool(state.buttons & gp.RIGHT_THUMB))
    out["chassis_vx"] = ly * CHASSIS_MAX
    out["chassis_vy"] = -lx * CHASSIS_MAX
    out["arm_vx"] = ry * ARM_MAX
    out["arm_vy"] = -rx * ARM_MAX
    lt = normalize_trigger(state.left_trigger)
    rt = normalize_trigger(state.right_trigger)
    out["arm_vz"] = (rt - lt) * ARM_MAX
    x = 1.0 if state.buttons & gp.X else 0.0
    y = 1.0 if state.buttons & gp.Y else 0.0
    up = 1.0 if state.buttons & gp.DPAD_UP else 0.0
    down = 1.0 if state.buttons & gp.DPAD_DOWN else 0.0
    left = 1.0 if state.buttons & gp.DPAD_LEFT else 0.0
    right = 1.0 if state.buttons & gp.DPAD_RIGHT else 0.0
    lb = 1.0 if state.buttons & gp.LEFT_SHOULDER else 0.0
    rb = 1.0 if state.buttons & gp.RIGHT_SHOULDER else 0.0
    out["arm_wx"] = (x - y) * ARM_ANGULAR_MAX
    out["arm_wy"] = -(up - down) * ARM_ANGULAR_MAX  # up = tip-up = -Y in base_link
    out["arm_wz"] = (left - right) * ARM_ANGULAR_MAX
    out["gimbal_yaw_rate"] = (lb - rb) * GIMBAL_MAX
    return out


def gamepad_neutral(state):
    lx, ly = normalize_stick(state.left_stick_x, state.left_stick_y)
    rx, ry = normalize_stick(state.right_stick_x, state.right_stick_y)
    if lx or ly or rx or ry:
        return False
    if state.left_trigger or state.right_trigger:
        return False
    blocked = (gp.LEFT_THUMB | gp.RIGHT_THUMB | gp.DPAD_UP | gp.DPAD_DOWN | gp.DPAD_LEFT | gp.DPAD_RIGHT |
               gp.LEFT_SHOULDER | gp.RIGHT_SHOULDER | gp.X | gp.Y | gp.B)
    return (state.buttons & blocked) == 0


def gamepad_control_active(state):
    lx, ly = normalize_stick(state.left_stick_x, state.left_stick_y)
    rx, ry = normalize_stick(state.right_stick_x, state.right_stick_y)
    return bool(lx or ly or rx or ry or state.left_trigger or state.right_trigger or state.buttons)


def et08_mapping(raw, handover_blocked=False):
    # Existing ET08 behavior for reference checks (range 671, signs -1/-1).
    def norm(value):
        rng = 671.0
        deadband = DEADBAND * rng
        if abs(value) <= deadband:
            return 0.0
        if value > 0:
            return max(0.0, min(1.0, (value - deadband) / (rng - deadband)))
        return min(0.0, max(-1.0, (value + deadband) / (rng - deadband)))
    out = {
        "source": "et08",
        "swerve_manual_control": False,
        "gimbal_manual_control": False,
        "arm_manual_control": False,
        "gantry_manual_control": False,
        "arm_mode": 0,
        "chassis_vx": 0.0, "chassis_vy": 0.0, "chassis_wz": 0.0,
        "arm_vx": 0.0, "arm_vy": 0.0, "arm_vz": 0.0,
        "arm_wx": 0.0, "arm_wy": 0.0, "arm_wz": 0.0,
        "gimbal_yaw_rate": 0.0,
        "gantry_vx_ratio": 0.0, "gantry_vy_ratio": 0.0,
    }
    right_x = norm(raw["right_stick_x"])
    right_y = norm(raw["right_stick_y"])
    left_x = norm(raw["left_stick_x"])
    left_y = norm(raw["left_stick_y"])
    if raw["sa"] == 1:
        if raw["sc"] == 3:
            # Center position selects Gantry; arm stays idle locked.
            out["arm_mode"] = 0
            if not handover_blocked:
                out["gantry_manual_control"] = True
                out["gantry_vx_ratio"] = right_y
                out["gantry_vy_ratio"] = right_x
        elif handover_blocked:
            out["arm_mode"] = 0
        else:
            out["arm_manual_control"] = True
            if raw["sc"] == 1:
                out["arm_mode"] = ARM_TELEOP
                out["arm_vx"] = right_y * ARM_MAX
                out["arm_vy"] = right_x * ARM_MAX
                out["arm_vz"] = left_y * ARM_MAX
                out["arm_wz"] = left_x * ARM_ANGULAR_MAX
            elif raw["sc"] == 2:
                out["arm_mode"] = 1
            else:
                out["arm_mode"] = 0
    elif raw["sa"] == 2 and raw["sc"] in (1, 2, 3):
        out["swerve_manual_control"] = True
        out["gimbal_manual_control"] = True
        out["chassis_wz"] = left_y * 2.0
        out["chassis_vx"] = -right_y * CHASSIS_MAX
        out["chassis_vy"] = -right_x * CHASSIS_MAX
        out["gimbal_yaw_rate"] = left_x * GIMBAL_MAX
    return out


class StreamState:
    def __init__(self):
        self.session = None
        self.sequence = 0
        self.packet = None
        self.last_at = None

    def ingest(self, packet, now_ns):
        if self.session is None or packet.session > self.session:
            self.session = packet.session
            self.sequence = packet.sequence
            self.packet = packet
            self.last_at = now_ns
            return "new"
        if packet.session < self.session or packet.sequence <= self.sequence:
            return "rejected"
        self.sequence = packet.sequence
        self.packet = packet
        self.last_at = now_ns
        return "accepted"

    def online(self, now_ns):
        return (self.packet is not None and self.packet.state.connected and
                self.last_at is not None and now_ns >= self.last_at and
                now_ns - self.last_at <= SOURCE_TIMEOUT_MS * 1_000_000)


class Slot:
    def __init__(self):
        self.online = False
        self.has_sample = False
        self.received_at = None
        self.raw = None
        self.prev_valid = False
        self.prev_buttons = 0
        self.seen_receiver_session = 0
        self.seen_session = 0
        self.seen_sequence = 0
        self.seen_disable_seq = 0
        self.has_operation = False
        self.last_operation = None
        self.armed = False
        self.enable_requested = False
        self.fresh_enable = False
        self.disable_pending = False
        # ET08 fields
        self.prev_sa = 0
        self.prev_sc = 0
        self.prev_sd = 0
        self.released = False
        self.released_at = None
        self.arm_after = None
        self.selection = [False, False, False, False]
        self.selection_revision = [0, 0, 0, 0]
        # Last usable ET08 selection mode ("other"/"arm"/"gantry") and handover
        # wait latched until neutral is observed in the current arm/gantry mode.
        self.prev_et08_mode = "other"
        self.et08_handover_pending = False


class ManagerModel:
    def __init__(self):
        self.gamepad = Slot()
        self.et08 = Slot()
        self.priority = ["gamepad", "et08"]
        self.selected = ""
        self.sequence = 0
        self.last_epoch = 0
        self.channel_epochs = [0, 0, 0, 0]
        self.channel_selected = [False, False, False, False]
        self.channel_seen_revision = [0, 0, 0, 0]
        self.global_authorized = False

    def slot(self, source):
        return self.gamepad if source == "gamepad" else self.et08

    @staticmethod
    def reset_auth(slot, arm_after):
        slot.armed = False
        slot.released = False
        slot.enable_requested = False
        slot.fresh_enable = False
        slot.disable_pending = False
        slot.released_at = None
        slot.arm_after = arm_after
        slot.prev_et08_mode = "other"
        slot.et08_handover_pending = False

    @staticmethod
    def slot_online(slot, now_ms):
        return (slot.has_sample and slot.online and slot.received_at is not None and
                slot.received_at <= now_ms and now_ms - slot.received_at <= SOURCE_TIMEOUT_MS)

    @staticmethod
    def is_idle(slot, now_ms):
        if not slot.has_operation or slot.last_operation is None:
            return True
        if now_ms < slot.last_operation:
            return False
        return (now_ms - slot.last_operation) / 1000.0 > IDLE_TIMEOUT_S

    def choose_source(self, now_ms):
        for source in self.priority:
            slot = self.slot(source)
            if self.slot_online(slot, now_ms) and not self.is_idle(slot, now_ms):
                return source
        if ("gamepad" in self.priority and self.selected == "gamepad" and
                self.slot_online(self.gamepad, now_ms) and self.gamepad.armed):
            return "gamepad"
        return ""

    @staticmethod
    def note_selection(slot, swerve, gimbal, arm, gantry):
        selected = (bool(swerve), bool(gimbal), bool(arm), bool(gantry))
        for index in range(4):
            if slot.selection[index] != selected[index]:
                slot.selection[index] = selected[index]
                slot.selection_revision[index] += 1

    def note_source_selection(self, slot, usable, sa, sc):
        swerve_gimbal = usable and sa == 2 and sc in (1, 2, 3)
        arm = usable and sa == 1
        gantry = usable and sa == 1 and sc == 3
        self.note_selection(slot, swerve_gimbal, swerve_gimbal, arm, gantry)

    def reset_channel_epochs(self):
        for index in range(4):
            self.channel_epochs[index] = 0
            self.channel_selected[index] = False
            self.channel_seen_revision[index] = 0
        self.global_authorized = False

    def neutral_output(self, source):
        return {
            "source": source,
            "swerve_manual_control": False,
            "gimbal_manual_control": False,
            "arm_manual_control": False,
            "gantry_manual_control": False,
            "arm_mode": 0,
            "chassis_vx": 0.0, "chassis_vy": 0.0, "chassis_wz": 0.0,
            "arm_vx": 0.0, "arm_vy": 0.0, "arm_vz": 0.0,
            "arm_wx": 0.0, "arm_wy": 0.0, "arm_wz": 0.0,
            "gimbal_yaw_rate": 0.0,
            "gantry_vx_ratio": 0.0, "gantry_vy_ratio": 0.0,
            "sequence": self.sequence,
            "swerve_epoch": 0, "gimbal_epoch": 0, "arm_epoch": 0,
            "gantry_epoch": 0,
        }

    def update_channel_epochs(self, active, mapping, now_ms):
        if not self.global_authorized:
            self.reset_channel_epochs()
            self.global_authorized = True

        def update_selected(index, selected, key):
            revision = active.selection_revision[index]
            if not selected:
                self.channel_epochs[index] = 0
                self.channel_selected[index] = False
                self.channel_seen_revision[index] = revision
                mapping[key] = 0
                return True
            if (self.channel_epochs[index] == 0 or
                    revision != self.channel_seen_revision[index]):
                allocated = self.allocate_epoch(now_ms)
                if allocated == 0:
                    return False
                self.channel_epochs[index] = allocated
            self.channel_selected[index] = True
            self.channel_seen_revision[index] = revision
            mapping[key] = self.channel_epochs[index]
            return True

        # Defensive mutual-exclusion guard: SA selects at most one of arm or
        # gantry. A simultaneous request rejects both manual selections and
        # zeroes their motion while keeping the arm idle-lock epoch.
        if mapping["arm_manual_control"] and mapping["gantry_manual_control"]:
            mapping["arm_manual_control"] = False
            mapping["gantry_manual_control"] = False
            mapping["arm_mode"] = 0
            for key in ("arm_vx", "arm_vy", "arm_vz",
                        "arm_wx", "arm_wy", "arm_wz"):
                mapping[key] = 0.0
            mapping["gantry_vx_ratio"] = 0.0
            mapping["gantry_vy_ratio"] = 0.0
        if not update_selected(
                0, bool(mapping["swerve_manual_control"]), "swerve_epoch"):
            return False
        if self.channel_epochs[1] == 0 and mapping["gimbal_manual_control"]:
            self.channel_epochs[1] = self.allocate_epoch(now_ms)
            if self.channel_epochs[1] == 0:
                return False
        mapping["gimbal_epoch"] = self.channel_epochs[1]
        # Gantry allocates only on an explicit centered selection; once granted
        # its generation stays for the rest of this global authorization.
        if self.channel_epochs[3] == 0 and mapping["gantry_manual_control"]:
            allocated = self.allocate_epoch(now_ms)
            if allocated == 0:
                return False
            self.channel_epochs[3] = allocated
        self.channel_selected[3] = bool(mapping["gantry_manual_control"])
        self.channel_seen_revision[3] = active.selection_revision[3]
        mapping["gantry_epoch"] = self.channel_epochs[3]
        # Arm selection is tracked for the whole SA=1 group (including waiting
        # and SC=3), so 1/2 <-> 3 keeps arm_epoch; leaving SA=1 re-enters new.
        arm_revision = active.selection_revision[2]
        arm_selected = bool(active.selection[2])
        reentered_arm = arm_selected and (
            not self.channel_selected[2] or
            arm_revision != self.channel_seen_revision[2])
        if self.channel_epochs[2] == 0 or reentered_arm:
            allocated = self.allocate_epoch(now_ms)
            if allocated == 0:
                return False
            self.channel_epochs[2] = allocated
        self.channel_selected[2] = arm_selected
        self.channel_seen_revision[2] = arm_revision
        mapping["arm_epoch"] = self.channel_epochs[2]
        return True

    def receive_gamepad(self, raw, now_ms):
        slot = self.gamepad
        if not raw["online"]:
            slot.has_sample = True
            slot.online = False
            slot.received_at = now_ms
            slot.raw = raw
            if raw.get("disable_seq", 0) > slot.seen_disable_seq:
                slot.seen_disable_seq = raw.get("disable_seq", 0)
            slot.prev_valid = False
            slot.prev_buttons = 0
            slot.has_operation = False
            self.reset_auth(slot, now_ms)
            self.note_selection(slot, False, False, False, False)
            return
        had_sample = slot.has_sample
        was_online = slot.has_sample and slot.online
        stream_changed = had_sample and (
            raw["receiver_session"] != slot.seen_receiver_session or
            raw["session"] != slot.seen_session)
        stale = had_sample and not stream_changed and raw["sequence"] < slot.seen_sequence
        if stale:
            return
        duplicate = had_sample and not stream_changed and raw["sequence"] == slot.seen_sequence
        if duplicate:
            # Receiver heartbeat repeats the last packet: never refresh liveness,
            # state, activity, or button edges.
            return
        timeout_gap = (had_sample and slot.received_at is not None and
                       now_ms >= slot.received_at and
                       now_ms - slot.received_at > SOURCE_TIMEOUT_MS)
        gap = not had_sample or not was_online or stream_changed or timeout_gap
        if stream_changed or not had_sample or raw["sequence"] > slot.seen_sequence:
            slot.seen_receiver_session = raw["receiver_session"]
            slot.seen_session = raw["session"]
            slot.seen_sequence = raw["sequence"]
        disable_event = False
        if gap:
            slot.prev_valid = False
            slot.has_operation = False
            self.reset_auth(slot, now_ms)
            slot.seen_disable_seq = raw.get("disable_seq", 0)
        elif raw.get("disable_seq", 0) != slot.seen_disable_seq:
            disable_event = True
            if raw.get("disable_seq", 0) > slot.seen_disable_seq:
                slot.seen_disable_seq = raw.get("disable_seq", 0)
        slot.has_sample = True
        slot.online = True
        slot.received_at = now_ms
        slot.raw = raw
        self.note_selection(slot, True, True, True, False)
        state = make_state(**raw["state"])
        if gamepad_control_active(state):
            slot.has_operation = True
            slot.last_operation = now_ms
        buttons = raw["state"]["buttons"]
        b_pressed = bool(buttons & gp.B)
        if disable_event or b_pressed:
            # B/persistent disable has priority over A in the same frame and is
            # latched until the next tick.
            slot.disable_pending = True
            slot.armed = False
            slot.enable_requested = False
            slot.fresh_enable = False
        elif slot.prev_valid:
            a_now = bool(buttons & gp.A)
            a_prev = bool(slot.prev_buttons & gp.A)
            if a_now and not a_prev and gamepad_neutral(state):
                if not slot.armed:
                    slot.enable_requested = True
                slot.fresh_enable = True
        slot.prev_valid = True
        slot.prev_buttons = buttons

    def receive_et08(self, raw, now_ms):
        slot = self.et08
        if raw["receiver_session"] == 0:
            slot.has_sample = True
            slot.online = False
            slot.received_at = now_ms
            slot.raw = raw
            slot.prev_valid = False
            slot.has_operation = False
            self.reset_auth(slot, now_ms)
            self.note_selection(slot, False, False, False, False)
            return
        had_sample = slot.has_sample
        was_online = slot.has_sample and slot.online
        if had_sample and raw["receiver_session"] < slot.seen_receiver_session:
            return
        stream_changed = (
            had_sample and raw["receiver_session"] != slot.seen_receiver_session)
        timeout_gap = (had_sample and was_online and slot.received_at is not None and
                       now_ms >= slot.received_at and
                       now_ms - slot.received_at > SOURCE_TIMEOUT_MS)
        gap = not had_sample or not was_online or stream_changed or timeout_gap
        if stream_changed or not had_sample:
            slot.seen_receiver_session = raw["receiver_session"]
        if gap:
            slot.prev_valid = False
            slot.has_operation = False
            self.reset_auth(slot, now_ms)
            slot.seen_disable_seq = raw["disable_seq"]
        slot.has_sample = True
        slot.online = bool(raw["online"])
        slot.received_at = now_ms
        slot.raw = raw
        self.note_source_selection(
            slot, bool(raw["online"]) and raw["sd"] == 1, raw["sa"], raw["sc"])
        if not raw["online"]:
            if raw["disable_seq"] > slot.seen_disable_seq:
                slot.seen_disable_seq = raw["disable_seq"]
            slot.prev_valid = False
            slot.has_operation = False
            self.reset_auth(slot, now_ms)
            return
        disabled = raw["sd"] == 2
        enabled = raw["sd"] == 1
        invalid = not disabled and not enabled
        neutral = all(abs(raw[k]) <= DEADBAND * 671 for k in
                      ("right_stick_x", "right_stick_y",
                       "left_stick_x", "left_stick_y"))
        stick = not neutral
        mode_edge = (not gap and slot.prev_valid and
                     (raw["sa"] != slot.prev_sa or raw["sc"] != slot.prev_sc or
                      raw["sd"] != slot.prev_sd))
        disable_event = False
        if not gap and raw["disable_seq"] != slot.seen_disable_seq:
            disable_event = True
            if raw["disable_seq"] > slot.seen_disable_seq:
                slot.seen_disable_seq = raw["disable_seq"]
        # Observe selection changes on every received frame, including other
        # gears passed between two Manager updates. Uncentered handover
        # involving gantry waits for neutral in the current arm/gantry mode.
        if enabled and not disable_event:
            if raw["sa"] == 1:
                mode = "gantry" if raw["sc"] == 3 else "arm"
            else:
                mode = "other"
            if mode != "other":
                handover_from_gantry = (
                    mode == "gantry" or slot.prev_et08_mode == "gantry")
                if (not neutral and mode != slot.prev_et08_mode and
                        handover_from_gantry):
                    slot.et08_handover_pending = True
                if neutral:
                    slot.et08_handover_pending = False
            elif slot.prev_et08_mode == "gantry" and not neutral:
                slot.et08_handover_pending = True
            slot.prev_et08_mode = mode
        else:
            slot.et08_handover_pending = False
            slot.prev_et08_mode = "other"
        if stick or mode_edge or (disable_event and self.selected == "et08"):
            slot.has_operation = True
            slot.last_operation = now_ms
        selected_here = (self.selected == "et08" and slot.arm_after is not None and
                         now_ms > slot.arm_after)
        if selected_here:
            if disable_event:
                arm_after = slot.arm_after
                self.reset_auth(slot, now_ms)
                slot.arm_after = arm_after
                slot.disable_pending = True
            elif invalid:
                slot.armed = False
                slot.released = False
                slot.enable_requested = False
                slot.disable_pending = True
            elif disabled:
                slot.armed = False
                slot.enable_requested = False
                if neutral:
                    slot.released = True
                    slot.released_at = now_ms
                else:
                    slot.released = False
            else:
                if slot.armed:
                    pass
                elif neutral and slot.released and slot.released_at is not None and now_ms > slot.released_at:
                    slot.enable_requested = True
                elif not neutral:
                    slot.released = False
                    slot.enable_requested = False
        slot.prev_valid = True
        slot.prev_sa = raw["sa"]
        slot.prev_sc = raw["sc"]
        slot.prev_sd = raw["sd"]

    def reset_all(self, now_ms):
        for slot in (self.et08, self.gamepad):
            self.reset_auth(slot, now_ms)

    def allocate_epoch(self, now_ms):
        if self.last_epoch >= MAX_EPOCH:
            return 0
        candidate = max(1, now_ms * 1000)
        if candidate <= self.last_epoch:
            candidate = self.last_epoch + 1
        if candidate > MAX_EPOCH:
            self.last_epoch = MAX_EPOCH
            return 0
        self.last_epoch = candidate
        return candidate

    def update(self, now_ms):
        self.sequence += 1
        for slot in (self.et08, self.gamepad):
            if not self.slot_online(slot, now_ms):
                if (slot.armed or slot.prev_valid or slot.has_operation or
                        slot.released or slot.enable_requested or
                        slot.disable_pending or slot.fresh_enable):
                    slot.armed = False
                    slot.prev_valid = False
                    slot.has_operation = False
                    self.reset_auth(slot, now_ms)
        next_source = self.choose_source(now_ms)
        force_neutral = False
        if next_source != self.selected:
            fresh_enable = (next_source == "gamepad" and self.gamepad.fresh_enable and
                            self.gamepad.online and self.gamepad.has_sample)
            self.selected = next_source
            self.reset_all(now_ms)
            if fresh_enable:
                self.gamepad.enable_requested = True
            force_neutral = True
        output = self.neutral_output(self.selected)
        if not self.selected:
            self.reset_channel_epochs()
            self.reset_all(now_ms)
            return output
        active = self.slot(self.selected)
        for slot in (self.et08, self.gamepad):
            if slot is not active:
                slot.armed = False
                slot.enable_requested = False
                slot.fresh_enable = False
                slot.disable_pending = False
                slot.released = False
        if not self.slot_online(active, now_ms):
            self.reset_channel_epochs()
            return output
        if self.selected == "et08":
            if active.disable_pending:
                arm_after = active.arm_after
                self.reset_all(now_ms)
                active.arm_after = arm_after
                force_neutral = True
            else:
                sd = active.raw["sd"]
                enabled = sd == 1
                disabled = sd == 2
                if not enabled and not disabled:
                    self.reset_all(now_ms)
                    force_neutral = True
                elif not enabled:
                    self.reset_auth(self.gamepad, now_ms)
                    active.armed = False
                    active.enable_requested = False
                    force_neutral = True
                elif not active.armed:
                    neutral = all(abs(active.raw[k]) <= DEADBAND * 671 for k in
                                  ("right_stick_x", "right_stick_y",
                                   "left_stick_x", "left_stick_y"))
                    if active.enable_requested and neutral:
                        active.armed = True
                    else:
                        force_neutral = True
            active.fresh_enable = False
        else:
            b_pressed = bool(active.raw["state"]["buttons"] & gp.B)
            if active.disable_pending or b_pressed:
                keep_enable = (not b_pressed) and active.enable_requested
                self.reset_all(now_ms)
                active.enable_requested = keep_enable
                force_neutral = True
            elif not active.armed and not force_neutral:
                if active.enable_requested:
                    active.armed = True
                    active.enable_requested = False
                else:
                    force_neutral = True
            elif active.armed:
                active.enable_requested = False
            active.fresh_enable = False
        if force_neutral or not active.armed:
            self.reset_channel_epochs()
            return self.neutral_output(self.selected)
        if self.selected == "et08":
            mapping = et08_mapping(active.raw, active.et08_handover_pending)
        else:
            state = active.raw["state"]
            zero_motion = self.is_idle(active, now_ms)
            mapping = map_gamepad(make_state(**state), zero_motion)
        mapping["sequence"] = self.sequence
        if not self.update_channel_epochs(active, mapping, now_ms):
            self.reset_channel_epochs()
            active.armed = False
            active.enable_requested = False
            return self.neutral_output(self.selected)
        return mapping

def raw_gamepad(
    receiver_session=1, session=100, sequence=1, online=True, buttons=0,
    left_trigger=0, right_trigger=0, left_x=0, left_y=0, right_x=0, right_y=0,
    disable_seq=0):
    return {
        "online": online, "receiver_session": receiver_session, "session": session,
        "sequence": sequence, "disable_seq": disable_seq,
        "state": {"connected": True, "controller": 0, "buttons": buttons,
                  "left_trigger": left_trigger, "right_trigger": right_trigger,
                  "left_stick_x": left_x, "left_stick_y": left_y,
                  "right_stick_x": right_x, "right_stick_y": right_y},
    }



def raw_et08(online=True, sa=2, sc=2, sd=1,
             right_x=0, right_y=0, left_x=0, left_y=0,
             receiver_session=1, disable_seq=0):
    return {"online": online, "sa": sa, "sc": sc, "sd": sd,
            "receiver_session": receiver_session, "disable_seq": disable_seq,
            "right_stick_x": right_x, "right_stick_y": right_y,
            "left_stick_x": left_x, "left_stick_y": left_y}


def check_protocol():
    fixed_frame = bytes.fromhex(
        "4547504202010100efcdab8967452301"
        "2a000000000000000700000000000000"
        "011111e70080ff7f2efb2e16d5e59654")
    state = make_state(
        connected=True, controller=1,
        buttons=gp.A | gp.LEFT_SHOULDER | gp.DPAD_UP,
        left_trigger=17, right_trigger=231,
        left_stick_x=-32768, left_stick_y=32767, right_stick_x=-1234, right_stick_y=5678)
    packet = gp.GamepadPacket(
        session=0x0123456789ABCDEF, sequence=42, disable_seq=7, state=state)
    frame = gp.encode_packet(packet)
    assert len(frame) == gp.FRAME_SIZE == 48
    assert frame == fixed_frame
    assert frame[:4] == b"EGPB" and frame[4] == 2
    decoded = gp.decode_packet(frame)
    assert decoded == packet
    assert decoded.disable_seq == 7
    fixed_decoded = gp.decode_packet(fixed_frame)
    assert fixed_decoded.session == 0x0123456789ABCDEF
    assert fixed_decoded.sequence == 42 and fixed_decoded.disable_seq == 7
    assert fixed_decoded.state.controller == 1
    assert fixed_decoded.state.buttons == gp.A | gp.LEFT_SHOULDER | gp.DPAD_UP
    assert fixed_decoded.state.left_trigger == 17 and fixed_decoded.state.right_trigger == 231
    assert fixed_decoded.state.left_stick_x == -32768
    assert fixed_decoded.state.left_stick_y == 32767
    assert fixed_decoded.state.right_stick_x == -1234
    assert fixed_decoded.state.right_stick_y == 5678

    bad_cases = [
        frame[:47],
        frame + b"\x00",
        b"XGPB" + frame[4:],
        frame[:4] + b"\x01" + frame[5:],
        frame[:5] + b"\x02" + frame[6:],
        frame[:6] + b"\x04" + frame[7:],
        frame[:7] + b"\x01" + frame[8:],
        frame[:8] + bytes(8) + frame[16:],
        frame[:16] + bytes(8) + frame[24:],
        frame[:32] + struct.pack("<H", 0x0400) + frame[34:],
        frame[:44] + bytes([frame[44] ^ 0x80]) + frame[45:],
    ]
    for bad in bad_cases:
        try:
            gp.decode_packet(bad)
        except ValueError:
            pass
        else:
            raise AssertionError("错误帧被接受了")
    for good_target in ("127.0.0.1", "172.30.98.229", "10.0.0.1", "192.168.1.1"):
        assert gp.is_local_ipv4_literal(good_target), good_target
    for bad_target in ("0.0.0.0", "255.255.255.255", "8.8.8.8", "224.0.0.1", "localhost"):
        assert not gp.is_local_ipv4_literal(bad_target), bad_target
    print("通过 protocol：48 字节 v2 帧往返、disable_seq、CRC/magic/version/flags/保留位/范围拒绝、本地地址保护")


def check_stream():
    stream = StreamState()
    p1 = gp.GamepadPacket(1000, 1, 0, make_state(left_stick_x=100))
    p2 = gp.GamepadPacket(1000, 2, 0, make_state(left_stick_x=200))
    p4 = gp.GamepadPacket(1000, 4, 2, make_state(buttons=gp.B))
    new_session = gp.GamepadPacket(2000, 1, 0, make_state(left_stick_x=500))
    t0 = 1_000_000_000
    assert stream.ingest(p1, t0) == "new" and stream.online(t0 + 200_000_000)
    assert not stream.online(t0 + 200_000_001)
    assert stream.ingest(p2, t0 + 10_000_000) == "accepted"
    assert stream.ingest(p2, t0 + 20_000_000) == "rejected"  # duplicate
    assert stream.ingest(p1, t0 + 30_000_000) == "rejected"  # out-of-order
    assert stream.last_at == t0 + 10_000_000
    assert not stream.online(t0 + 10_000_000 + 200_000_001)
    assert stream.ingest(p4, t0 + 40_000_000) == "accepted"  # sequence gap allowed
    assert stream.packet.state.buttons & gp.B and stream.packet.disable_seq == 2
    assert stream.ingest(new_session, t0 + 50_000_000) == "new"
    assert stream.ingest(p4, t0 + 60_000_000) == "rejected"  # old session
    assert stream.packet.session == 2000 and stream.packet.state.left_stick_x == 500
    disconnected = gp.GamepadPacket(2000, 2, 3, make_state(connected=False))
    assert stream.ingest(disconnected, t0 + 70_000_000) == "accepted"
    assert not stream.online(t0 + 70_000_000)
    print("通过 stream：会话切换、重复/乱序/旧会话复用、序号跳跃、失能序列、超时边界、断开")


def check_mapping():
    # Half/full/diagonal sticks with radial deadzone and linear rescale.
    x = 16384 / 32767.0
    expected = (x - DEADBAND) / (1.0 - DEADBAND)
    sx, sy = normalize_stick(16384, 0)
    assert close(sx, expected) and sy == 0.0
    assert close(sx, 0.46810, tol=1e-4)  # half raw -> ~0.468 after deadzone rescale
    assert normalize_stick(1000, 0) == (0.0, 0.0)  # inside radial deadzone
    fx, fy = normalize_stick(32767, 32767)  # full diagonal
    assert close(math.hypot(fx, fy), 1.0)
    assert close(fx, math.sqrt(0.5)) and close(fy, math.sqrt(0.5))

    full_up = map_gamepad(make_state(left_stick_y=32767))
    assert close(full_up["chassis_vx"], 3.0) and full_up["chassis_vy"] == 0.0
    full_right = map_gamepad(make_state(left_stick_x=32767))
    assert close(full_right["chassis_vy"], -3.0) and full_right["chassis_vx"] == 0.0
    diagonal = map_gamepad(make_state(left_stick_x=32767, left_stick_y=32767))
    speed = math.hypot(diagonal["chassis_vx"], diagonal["chassis_vy"])
    assert close(speed, 3.0)
    assert close(diagonal["chassis_vx"], 3.0 * math.sqrt(0.5))

    half_chassis = map_gamepad(make_state(left_stick_x=-16384, left_stick_y=16384))
    half_magnitude = (16384 / 32767.0) * math.sqrt(2.0)
    half_scaled = (half_magnitude - DEADBAND) / (1.0 - DEADBAND)
    half_component = half_scaled / math.sqrt(2.0)
    assert close(half_chassis["chassis_vx"], half_component * 3.0)
    assert close(half_chassis["chassis_vy"], half_component * 3.0)

    arm_up = map_gamepad(make_state(right_stick_y=32767))
    assert close(arm_up["arm_vx"], 0.2) and arm_up["arm_vy"] == 0.0
    arm_right = map_gamepad(make_state(right_stick_x=32767))
    assert close(arm_right["arm_vy"], -0.2)
    arm_diagonal = map_gamepad(make_state(right_stick_x=32767, right_stick_y=32767))
    assert close(math.hypot(arm_diagonal["arm_vx"], arm_diagonal["arm_vy"]), 0.2)

    # Triggers normalize separately and scale linearly; RT - LT.
    for raw_trigger, normalized in ((0, 0.0), (128, 128 / 255.0), (255, 1.0)):
        assert close(normalize_trigger(raw_trigger), normalized)
    rt = map_gamepad(make_state(right_trigger=255))
    lt = map_gamepad(make_state(left_trigger=255))
    both = map_gamepad(make_state(right_trigger=255, left_trigger=255))
    assert close(rt["arm_vz"], 0.2) and close(lt["arm_vz"], -0.2) and both["arm_vz"] == 0.0

    # Buttons: LB/RB gimbal, dpad yaw/pitch, X/Y roll, opposite pairs cancel.
    assert close(map_gamepad(make_state(buttons=gp.LEFT_SHOULDER))["gimbal_yaw_rate"], 2.0)
    assert close(map_gamepad(make_state(buttons=gp.RIGHT_SHOULDER))["gimbal_yaw_rate"], -2.0)
    assert close(map_gamepad(make_state(buttons=gp.LEFT_SHOULDER | gp.RIGHT_SHOULDER))["gimbal_yaw_rate"], 0.0)
    assert close(map_gamepad(make_state(buttons=gp.DPAD_LEFT))["arm_wz"], 0.5)
    assert close(map_gamepad(make_state(buttons=gp.DPAD_RIGHT))["arm_wz"], -0.5)
    assert close(map_gamepad(make_state(buttons=gp.DPAD_LEFT | gp.DPAD_RIGHT))["arm_wz"], 0.0)
    assert close(map_gamepad(make_state(buttons=gp.DPAD_UP))["arm_wy"], -0.5)
    assert close(map_gamepad(make_state(buttons=gp.DPAD_DOWN))["arm_wy"], 0.5)
    assert close(map_gamepad(make_state(buttons=gp.DPAD_UP | gp.DPAD_DOWN))["arm_wy"], 0.0)
    assert close(map_gamepad(make_state(buttons=gp.X))["arm_wx"], 0.5)
    assert close(map_gamepad(make_state(buttons=gp.Y))["arm_wx"], -0.5)
    assert close(map_gamepad(make_state(buttons=gp.X | gp.Y))["arm_wx"], 0.0)

    # Three manual channels nonzero in one frame, same message fields.
    mixed = map_gamepad(make_state(
        left_stick_x=32767, left_stick_y=32767, right_stick_x=32767, right_stick_y=32767,
        right_trigger=255, buttons=gp.LEFT_SHOULDER | gp.DPAD_LEFT | gp.DPAD_UP | gp.X))
    assert mixed["swerve_manual_control"] and mixed["gimbal_manual_control"] and mixed["arm_manual_control"]
    assert not mixed["gantry_manual_control"]
    assert mixed["arm_mode"] == ARM_TELEOP
    for key in ("chassis_vx", "chassis_vy", "arm_vx", "arm_vy", "arm_vz",
                "arm_wx", "arm_wy", "arm_wz", "gimbal_yaw_rate"):
        assert mixed[key] != 0.0, key
    centered = map_gamepad(make_state())
    assert centered["swerve_manual_control"] and centered["gimbal_manual_control"] and centered["arm_manual_control"]
    assert not centered["gantry_manual_control"]
    assert centered["source"] == "gamepad" and centered["swerve_manual_control"]
    for key in ("chassis_vx", "chassis_vy", "chassis_wz", "arm_vx", "arm_vy", "arm_vz",
                "arm_wx", "arm_wy", "arm_wz", "gimbal_yaw_rate"):
        assert centered[key] == 0.0, key

    # ET08 full-scale mapping keeps its original 671 range/sign behavior.
    et08 = et08_mapping(raw_et08(
        sa=2, sc=2, sd=1, right_x=-671, right_y=-671, left_x=671, left_y=0))
    assert close(et08["chassis_vx"], 3.0) and close(et08["chassis_vy"], 3.0)
    assert close(et08["gimbal_yaw_rate"], 2.0)
    assert not et08["gantry_manual_control"]
    assert et08["gantry_vx_ratio"] == 0.0 and et08["gantry_vy_ratio"] == 0.0
    et08_arm = et08_mapping(raw_et08(
        sa=1, sc=1, sd=1, right_x=-671, right_y=671, left_x=-671, left_y=671))
    assert close(et08_arm["arm_vx"], 0.2) and close(et08_arm["arm_vy"], -0.2)
    assert close(et08_arm["arm_vz"], 0.2) and close(et08_arm["arm_wz"], -0.5)
    assert not et08_arm["gantry_manual_control"]
    assert et08_arm["gantry_vx_ratio"] == 0.0 and et08_arm["gantry_vy_ratio"] == 0.0
    et08_unselected = et08_mapping(raw_et08(
        sa=3, sc=2, sd=1, right_x=-671, right_y=671, left_x=-671, left_y=671))
    assert not et08_unselected["gantry_manual_control"]
    assert not et08_unselected["swerve_manual_control"]
    assert not et08_unselected["gimbal_manual_control"]
    assert not et08_unselected["arm_manual_control"]
    assert et08_unselected["arm_mode"] == 0
    for key in ("chassis_vx", "chassis_vy", "chassis_wz", "arm_vx", "arm_vy", "arm_vz",
                "arm_wx", "arm_wy", "arm_wz", "gimbal_yaw_rate",
                "gantry_vx_ratio", "gantry_vy_ratio"):
        assert et08_unselected[key] == 0.0, key
    for invalid_sa in (0, 4):
        invalid = et08_mapping(raw_et08(sa=invalid_sa, sc=2, sd=1, right_y=-671))
        assert not invalid["gantry_manual_control"]
        assert invalid["gantry_vx_ratio"] == 0.0 and invalid["gantry_vy_ratio"] == 0.0
        assert not invalid["swerve_manual_control"]
        assert not invalid["arm_manual_control"]
    # ET08 SA=1 SC=3 center is Gantry manual: right_stick.y -> X,
    # right_stick.x -> Y, positive like arm, dimensionless [-1, 1], no arm speed.
    gantry_y = et08_mapping(raw_et08(sa=1, sc=3, sd=1, right_y=671))
    assert gantry_y["gantry_manual_control"] and not gantry_y["arm_manual_control"]
    assert gantry_y["arm_mode"] == 0 and not gantry_y["swerve_manual_control"]
    assert close(gantry_y["gantry_vx_ratio"], 1.0) and gantry_y["gantry_vy_ratio"] == 0.0
    for key in ("arm_vx", "arm_vy", "arm_vz", "arm_wx", "arm_wy", "arm_wz"):
        assert gantry_y[key] == 0.0, key
    gantry_x = et08_mapping(raw_et08(sa=1, sc=3, sd=1, right_x=-671))
    assert gantry_x["gantry_vx_ratio"] == 0.0 and close(gantry_x["gantry_vy_ratio"], -1.0)
    gantry_diag = et08_mapping(raw_et08(
        sa=1, sc=3, sd=1, right_x=-671, right_y=671))
    assert close(gantry_diag["gantry_vx_ratio"], 1.0)
    assert close(gantry_diag["gantry_vy_ratio"], -1.0)
    half_gantry = (320.0 - DEADBAND * 671.0) / (671.0 * (1.0 - DEADBAND))
    gantry_half = et08_mapping(raw_et08(
        sa=1, sc=3, sd=1, right_x=320, right_y=-320))
    assert close(gantry_half["gantry_vx_ratio"], -half_gantry)
    assert close(gantry_half["gantry_vy_ratio"], half_gantry)
    gantry_dead = et08_mapping(raw_et08(
        sa=1, sc=3, sd=1, right_x=40, right_y=-40, left_x=671, left_y=671))
    assert gantry_dead["gantry_manual_control"]
    assert gantry_dead["gantry_vx_ratio"] == 0.0
    assert gantry_dead["gantry_vy_ratio"] == 0.0
    gantry_left = et08_mapping(raw_et08(
        sa=1, sc=3, sd=1, left_x=671, left_y=-671))
    assert gantry_left["gantry_vx_ratio"] == 0.0
    assert gantry_left["gantry_vy_ratio"] == 0.0
    for sc in (0, 4):
        invalid_sc = et08_mapping(raw_et08(sa=1, sc=sc, sd=1, right_y=671))
        assert not invalid_sc["gantry_manual_control"]
        assert invalid_sc["gantry_vx_ratio"] == 0.0
        assert invalid_sc["gantry_vy_ratio"] == 0.0
        assert invalid_sc["arm_mode"] == 0 and invalid_sc["arm_vx"] == 0.0
    blocked_gantry = et08_mapping(
        raw_et08(sa=1, sc=3, sd=1, right_x=671, right_y=671),
        handover_blocked=True)
    assert not blocked_gantry["gantry_manual_control"]
    assert not blocked_gantry["arm_manual_control"]
    assert blocked_gantry["arm_mode"] == 0
    assert blocked_gantry["gantry_vx_ratio"] == 0.0
    assert blocked_gantry["gantry_vy_ratio"] == 0.0
    for key in ("arm_vx", "arm_vy", "arm_vz", "arm_wx", "arm_wy", "arm_wz"):
        assert blocked_gantry[key] == 0.0, key

    # ET08 raw counts use its 671 range/deadband; gamepad sticks use 32767
    # normalization only, so gamepad raw 671 is still inside its deadband.
    et08_deadband = et08_mapping(raw_et08(
        sa=2, sc=2, sd=1, right_x=40, right_y=-40, left_x=40, left_y=-40))
    assert et08_deadband["chassis_vx"] == 0.0 and et08_deadband["chassis_vy"] == 0.0
    assert et08_deadband["gimbal_yaw_rate"] == 0.0
    assert normalize_stick(671, 0) == (0.0, 0.0)
    small_x, small_y = normalize_stick(2000, 0)
    assert 0.0 < small_x < 0.1 and small_y == 0.0
    print("通过 mapping：半量/满量/对角摇杆、扳机、按键方向/取消、多通道同时、回中、ET08 参考（含 SA=1 SC=3 龙门与非法 SC 拒绝）")


def check_manager():
    # A neutral single enable: switch tick neutral, next tick three legacy channel epochs.
    model = ManagerModel()
    model.receive_gamepad(raw_gamepad(sequence=1), 0)
    out = model.update(0)
    assert out["source"] == "" and epochs_zero(out)
    model.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A), 20)
    out = model.update(20)
    assert out["source"] == "gamepad" and epochs_zero(out)
    model.receive_gamepad(raw_gamepad(sequence=3), 40)
    out = model.update(40)
    assert epochs_nonzero(out)
    epoch = epochs_of(out)
    assert out["swerve_manual_control"] and out["gimbal_manual_control"] and out["arm_manual_control"]
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    assert out["arm_mode"] == ARM_TELEOP

    # All three legacy channels simultaneously nonzero with the same channel epochs.
    model.receive_gamepad(raw_gamepad(
        sequence=4, left_x=32767, left_y=32767, right_x=32767, right_y=32767,
        right_trigger=255, buttons=gp.LEFT_SHOULDER | gp.DPAD_LEFT | gp.DPAD_UP | gp.X), 60)
    out = model.update(60)
    assert epochs_nonzero(out) and epochs_of(out) == epoch
    assert out["sequence"] == model.sequence
    for key in ("chassis_vx", "chassis_vy", "arm_vx", "arm_vy", "arm_vz",
                "arm_wx", "arm_wy", "arm_wz", "gimbal_yaw_rate"):
        assert out[key] != 0.0

    # Center: zero motion request but manual flags/modes and channel epochs retained.
    model.receive_gamepad(raw_gamepad(sequence=5), 80)
    out = model.update(80)
    assert epochs_nonzero(out) and epochs_of(out) == epoch
    assert out["swerve_manual_control"] and out["gimbal_manual_control"] and out["arm_manual_control"]
    assert out["arm_mode"] == ARM_TELEOP
    for key in ("chassis_vx", "chassis_vy", "arm_vx", "arm_vy", "arm_vz",
                "arm_wx", "arm_wy", "arm_wz", "gimbal_yaw_rate"):
        assert out[key] == 0.0

    # A pressed non-neutral does not enable.
    disabled = ManagerModel()
    disabled.receive_gamepad(raw_gamepad(sequence=1), 0)
    disabled.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A, left_y=32767), 20)
    out = disabled.update(20)
    assert out["source"] == "gamepad" and epochs_zero(out)
    out = disabled.update(40)
    assert out["source"] == "gamepad" and epochs_zero(out)
    disabled.receive_gamepad(raw_gamepad(sequence=3), 60)
    disabled.receive_gamepad(raw_gamepad(sequence=4, buttons=gp.A), 80)
    disabled.update(80)
    out = disabled.update(100)
    assert epochs_nonzero(out)

    # B priority over A in the same frame; B latched if released before tick.
    model.receive_gamepad(raw_gamepad(sequence=6, buttons=gp.A | gp.B), 100)
    out = model.update(100)
    assert out["source"] == "gamepad" and epochs_zero(out)
    assert not out["gantry_manual_control"]
    model.receive_gamepad(raw_gamepad(sequence=7), 101)
    out = model.update(120)
    assert out["source"] == "gamepad" and epochs_zero(out)
    model.receive_gamepad(raw_gamepad(sequence=8, buttons=gp.A), 140)
    out = model.update(140)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert epochs_newer(out, epoch)
    current_epoch = epochs_of(out)
    model.receive_gamepad(raw_gamepad(sequence=9, buttons=gp.B, left_y=32767), 180)
    model.receive_gamepad(raw_gamepad(sequence=10), 181)
    out = model.update(190)
    assert out["source"] == "gamepad" and epochs_zero(out)
    out = model.update(210)
    assert out["source"] == "gamepad" and epochs_zero(out)
    model.receive_gamepad(raw_gamepad(sequence=9, buttons=gp.A), 220)
    out = model.update(220)
    assert epochs_zero(out)
    model.receive_gamepad(raw_gamepad(sequence=11, buttons=gp.A), 240)
    out = model.update(240)
    assert epochs_nonzero(out) and epochs_newer(out, current_epoch)
    reenabled_epoch = epochs_of(out)

    # Idle > 0.5s retains authorization/channel epochs with zero motion if nobody takes
    # over. Each 20 ms receiver state is a new source sequence, not a duplicate.
    seq = 12
    model.receive_gamepad(raw_gamepad(sequence=seq), 260)
    model.receive_gamepad(raw_gamepad(sequence=seq), 280)  # duplicate, no liveness
    out = model.update(280)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    for t in range(300, 801, 20):
        seq += 1
        model.receive_gamepad(raw_gamepad(sequence=seq), t)
    out = model.update(800)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert epochs_of(out) == reenabled_epoch
    assert out["arm_mode"] == ARM_TELEOP
    for key in ("chassis_vx", "chassis_vy", "arm_vx", "arm_vy", "arm_vz",
                "arm_wx", "arm_wy", "arm_wz", "gimbal_yaw_rate"):
        assert out[key] == 0.0
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq, left_y=32767), 820)
    out = model.update(820)
    assert epochs_nonzero(out) and epochs_of(out) == reenabled_epoch
    assert out["chassis_vx"] > 0.0

    # ET08 takes over an idle authorized gamepad; old gamepad auth is revoked.
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq), 840)
    for t in range(860, 1301, 20):
        seq += 1
        model.receive_gamepad(raw_gamepad(sequence=seq), t)
    out = model.update(1300)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    model.receive_et08(raw_et08(sd=2), 1320)
    model.receive_et08(raw_et08(sd=1), 1340)
    for t in range(1360, 1541, 20):
        seq += 1
        model.receive_gamepad(raw_gamepad(sequence=seq), t)
        model.receive_et08(raw_et08(sd=1), t)
    out = model.update(1540)
    assert out["source"] == "et08" and epochs_zero(out)
    # ET08 keeps original centered release -> enable flow.
    model.receive_et08(raw_et08(sd=2), 1560)
    out = model.update(1560)
    assert out["source"] == "et08" and epochs_zero(out)
    model.receive_et08(raw_et08(sd=2), 1580)
    out = model.update(1580)
    assert out["source"] == "et08" and epochs_zero(out)
    model.receive_et08(raw_et08(sd=1), 1600)
    out = model.update(1600)
    assert out["source"] == "et08" and epochs_nonzero(out)
    et08_epoch = epochs_of(out)
    assert epochs_newer(out, reenabled_epoch)
    model.receive_et08(raw_et08(sd=1, right_x=-671, right_y=-671), 1620)
    out = model.update(1620)
    assert close(out["chassis_vx"], 3.0) and close(out["chassis_vy"], 3.0)
    assert epochs_of(out) == et08_epoch
    # Gamepad A retakes (default priority) with neutral switch tick + new channel epochs.
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq, buttons=gp.A), 1640)
    out = model.update(1640)
    assert out["source"] == "gamepad" and epochs_zero(out)
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq), 1660)
    out = model.update(1660)
    assert epochs_nonzero(out) and epochs_newer(out, et08_epoch)
    assert all(out[key] not in reenabled_epoch for key in EPOCH_KEYS[:3])
    assert out["gantry_epoch"] == 0

    # Offline frame revokes immediately.
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq, online=False), 1680)
    model.receive_et08(raw_et08(online=False), 1680)
    out = model.update(1680)
    assert out["source"] == "" and epochs_zero(out)
    # Reconnect requires fresh A; old heartbeat/sequence does not replay it.
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq), 1920)
    out = model.update(1920)
    assert out["source"] == "" and epochs_zero(out)
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq, buttons=gp.A), 1940)
    out = model.update(1940)
    assert out["source"] == "gamepad" and epochs_zero(out)
    out = model.update(1960)
    assert epochs_nonzero(out)
    old_auth_epoch = epochs_of(out)
    # Heartbeat timeout > 200 ms revokes; held A frame after timeout is baseline.
    out = model.update(2200)
    assert out["source"] == "" and epochs_zero(out)
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq, buttons=gp.A), 2220)
    out = model.update(2220)
    assert out["source"] == "gamepad" and epochs_zero(out)
    out = model.update(2240)
    assert out["source"] == "gamepad" and epochs_zero(out)
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq), 2260)
    seq += 1
    model.receive_gamepad(raw_gamepad(sequence=seq, buttons=gp.A), 2280)
    model.update(2280)
    out = model.update(2300)
    assert epochs_nonzero(out) and epochs_newer(out, old_auth_epoch)
    # Session change baseline with nonzero source disable_seq does not replay it.
    new_session_epoch = epochs_of(out)
    model.receive_gamepad(raw_gamepad(session=200, sequence=1, disable_seq=5), 2320)
    out = model.update(2320)
    assert out["source"] == "" and epochs_zero(out)
    model.receive_gamepad(raw_gamepad(session=200, sequence=2, buttons=gp.A, disable_seq=5), 2340)
    model.update(2340)
    out = model.update(2360)
    assert epochs_nonzero(out) and epochs_newer(out, new_session_epoch)
    # Receiver-session change with new neutral frame revokes.
    cur_epoch = epochs_of(out)
    model.receive_gamepad(raw_gamepad(receiver_session=2, session=200, sequence=3, disable_seq=5), 2380)
    out = model.update(2380)
    assert out["source"] == "" and epochs_zero(out)
    model.receive_gamepad(raw_gamepad(receiver_session=2, session=200, sequence=4, buttons=gp.A, disable_seq=5), 2400)
    out = model.update(2400)
    assert out["source"] == "gamepad" and epochs_zero(out)
    out = model.update(2420)
    assert epochs_nonzero(out) and epochs_newer(out, cur_epoch)
    # Duplicate/stale receiver heartbeat cannot extend the 200 ms liveness.
    cur_epoch = epochs_of(out)
    last_seq = 4
    for t in range(2440, 2661, 20):
        model.receive_gamepad(raw_gamepad(receiver_session=2, session=200, sequence=last_seq, disable_seq=5), t)
    out = model.update(2660)
    assert out["source"] == "" and epochs_zero(out)

    # Restart first frame with prior disable_seq baselines (no replay) and
    # requires a fresh A press; old A held is not an enable edge.
    restarted = ManagerModel()
    restarted.receive_gamepad(raw_gamepad(sequence=1, disable_seq=9, buttons=gp.A), 0)
    out = restarted.update(0)
    assert out["source"] == "gamepad" and epochs_zero(out)
    restarted.receive_gamepad(raw_gamepad(sequence=2, disable_seq=9, buttons=gp.A), 20)
    out = restarted.update(20)
    assert out["source"] == "gamepad" and epochs_zero(out)
    restarted.receive_gamepad(raw_gamepad(sequence=3, disable_seq=9), 40)
    restarted.receive_gamepad(raw_gamepad(sequence=4, disable_seq=9, buttons=gp.A), 60)
    restarted.update(60)
    out = restarted.update(80)
    assert epochs_nonzero(out)
    print("通过 manager 模型：A/B 优先级与锁存、非回中 A 拒绝、回中/归零、空闲保持、ET08 接管、超时/会话/旧包撤销、基线 disable_seq、过期心跳")


def packet_to_raw(packet, receiver_session=1, online=None):
    state = packet.state
    if online is None:
        online = state.connected
    return {
        "online": online,
        "receiver_session": receiver_session,
        "session": packet.session,
        "sequence": packet.sequence,
        "disable_seq": packet.disable_seq,
        "state": {
            "connected": state.connected,
            "controller": state.controller,
            "buttons": state.buttons,
            "left_trigger": state.left_trigger,
            "right_trigger": state.right_trigger,
            "left_stick_x": state.left_stick_x,
            "left_stick_y": state.left_stick_y,
            "right_stick_x": state.right_stick_x,
            "right_stick_y": state.right_stick_y,
        },
    }


def check_sender_losses():
    """Use the exact sender state machine from gamepad_protocol.py, drop frames
    in the middle, and verify normal loss vs B-loss vs disconnect-loss in manager.
    """
    sender = gp.GamepadSender(session=500, controller=0)
    model = ManagerModel()
    now = 0

    def send(state, drop=False, step_ms=10):
        nonlocal now
        packet = sender.next_packet(state)
        raw = packet_to_raw(packet)
        now += step_ms
        if not drop:
            model.receive_gamepad(raw, now)
            out = model.update(now)
        else:
            out = model.update(now)
        return packet, out

    # Enable with A on neutral: first source switch tick neutral, next enabled.
    _, out = send(make_state())
    assert out["source"] == "" and epochs_zero(out)
    _, out = send(make_state(buttons=gp.A))
    assert out["source"] == "gamepad" and epochs_zero(out)
    _, out = send(make_state())
    assert epochs_nonzero(out)
    epoch = epochs_of(out)

    # Normal single-frame loss (stick held, no B): must NOT stop or revoke.
    _, out = send(make_state(left_stick_y=32767))
    assert epochs_nonzero(out) and out["chassis_vx"] > 0.0
    packet_dropped, _ = send(make_state(left_stick_y=32767), drop=True)
    packet_next, out = send(make_state(left_stick_y=32767))
    assert packet_dropped.disable_seq == 0 and packet_next.disable_seq == 0
    assert packet_next.sequence == packet_dropped.sequence + 1
    assert epochs_nonzero(out) and epochs_of(out) == epoch
    assert close(out["chassis_vx"], 3.0)

    # B-only frame loss: N no B, N+1 is the only frame that sampled B and is
    # dropped, N+2 released B but continued pushing stick. Sender remembers
    # disable_seq=1 and N+2 must revoke authorization.
    packet_n, out = send(make_state(left_stick_y=32767))
    assert packet_n.disable_seq == 0 and epochs_nonzero(out)
    packet_b_only, _ = send(make_state(buttons=gp.B, left_stick_y=32767), drop=True)
    assert packet_b_only.disable_seq == 1 and packet_b_only.state.buttons & gp.B
    packet_after_b, out = send(make_state(left_stick_y=32767))
    assert packet_after_b.disable_seq == 1 and not (packet_after_b.state.buttons & gp.B)
    assert out["source"] == "gamepad" and epochs_zero(out)
    _, out = send(make_state())
    assert out["source"] == "gamepad" and epochs_zero(out)
    # Fresh neutral A re-authorizes with newer channel epochs.
    _, out = send(make_state(buttons=gp.A))
    assert epochs_nonzero(out) and epochs_newer(out, epoch)
    post_b_epoch = epochs_of(out)

    # Disconnect frame lost plus reconnect inside 200 ms: sender bumps
    # disable_seq on connected -> disconnected transition and reconnect frame
    # carries it, so manager must revoke instead of inheriting enable.
    _, out = send(make_state(left_stick_y=32767))
    assert epochs_nonzero(out) and epochs_of(out) == post_b_epoch
    disconnect_packet, _ = send(make_state(connected=False), drop=True, step_ms=10)
    assert disconnect_packet.disable_seq == 2 and not disconnect_packet.state.connected
    reconnect_packet, out = send(make_state(left_stick_y=32767), step_ms=20)
    assert reconnect_packet.disable_seq == 2 and reconnect_packet.state.connected
    assert reconnect_packet.sequence == disconnect_packet.sequence + 1
    assert out["source"] == "gamepad" and epochs_zero(out)
    _, out = send(make_state(left_stick_y=32767))
    assert epochs_zero(out)
    # Fresh neutral A restores control; moving stick continues same channel epochs.
    _, out = send(make_state())
    _, out = send(make_state(buttons=gp.A))
    assert epochs_nonzero(out) and epochs_newer(out, post_b_epoch)
    reconnect_epoch = epochs_of(out)
    _, out = send(make_state(left_stick_y=32767))
    assert epochs_nonzero(out) and epochs_of(out) == reconnect_epoch
    assert close(out["chassis_vx"], 3.0)

    # Delivered disconnect distinguishes offline path: offline immediately
    # revokes, and quick reconnect baseline still does not inherit enable.
    _, out = send(make_state(connected=False))
    assert out["source"] == "" and epochs_zero(out)
    reconnect_packet2, out = send(make_state(left_stick_y=32767))
    assert reconnect_packet2.disable_seq == sender.disable_seq >= 3
    assert out["source"] == "gamepad" and epochs_zero(out)
    _, out = send(make_state())
    _, out = send(make_state(buttons=gp.A))
    assert epochs_nonzero(out) and epochs_newer(out, reconnect_epoch)

    # Initial/restart baseline: a fresh sender starts disable_seq at 0 even if
    # B is held on first connected observation; manager first frame old A held
    # or old disable_seq is baseline, never an enable replay.
    fresh_sender = gp.GamepadSender(session=600)
    first = fresh_sender.next_packet(make_state(buttons=gp.B))
    assert first.disable_seq == 0 and first.sequence == 1
    second = fresh_sender.next_packet(make_state(buttons=gp.B))
    assert second.disable_seq == 0
    released = fresh_sender.next_packet(make_state())
    assert released.disable_seq == 0
    pressed = fresh_sender.next_packet(make_state(buttons=gp.B))
    assert pressed.disable_seq == 1
    print("通过 sender 丢包用例：实际 GamepadSender 帧；普通丢包保留 A 授权、仅 B 丢包保留 disable_seq 且需要新 A、断开丢失加快速重连会撤销、断开送达时不重放、重启基线不重放")


def check_channel_epochs():
    # ET08 swerve/gimbal plus arm idle-lock channel; ordinary heartbeats,
    # deselection, same-tick deselect/reselect, manual exit/reentry, dropped
    # disable event, source switch and restart channel-epoch invariants.
    model = ManagerModel()
    model.priority = ["et08"]

    def step(raw, t):
        model.receive_et08(raw, t)
        return model.update(t)

    out = step(raw_et08(sd=1, receiver_session=1, disable_seq=0), 0)
    assert out["source"] == "" and epochs_zero(out)
    out = step(raw_et08(sd=2, receiver_session=1, disable_seq=1), 20)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=2, receiver_session=1, disable_seq=1), 40)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=1, receiver_session=1, disable_seq=1), 60)
    assert out["source"] == "et08" and epochs_nonzero(out)
    assert out["swerve_manual_control"] and out["gimbal_manual_control"]
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    swerve_mode = epochs_of(out)

    # Ordinary heartbeat/speed changes keep all four epoch fields stable.
    out = step(raw_et08(sd=1, right_y=-671, receiver_session=1, disable_seq=1), 80)
    assert close(out["chassis_vx"], 3.0) and epochs_of(out) == swerve_mode
    out = step(raw_et08(sd=1, right_y=-671, receiver_session=1, disable_seq=1), 100)
    assert epochs_of(out) == swerve_mode

    # Selecting arm releases swerve and holds gimbal while the same global
    # authorization continues and the arm enters manual selection with a new
    # generation; no SD2 release is needed for this selection switch.
    out = step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 120)
    assert out["source"] == "et08" and out["arm_manual_control"]
    assert out["swerve_epoch"] == 0 and out["gimbal_epoch"] > 0
    assert out["arm_epoch"] > swerve_mode[2]
    arm_selected = epochs_of(out)

    # Intent change within the selected arm keeps its arm generation.
    out = step(raw_et08(sd=1, sa=1, sc=2, receiver_session=1, disable_seq=1), 140)
    assert out["arm_manual_control"] and out["arm_mode"] == 1
    assert epochs_of(out) == arm_selected

    # Manual arm exit (SA=3 unselected) keeps authorization as a nonzero
    # idle-lock arm_epoch with arm_manual_control=false/arm_mode=LOCK so the
    # upper arm emits execution_mode=4 idle lock; gimbal holds, swerve stays
    # deselected at 0 and gantry stays unselected at 0.
    out = step(raw_et08(sd=1, sa=3, sc=2, receiver_session=1, disable_seq=1), 160)
    assert out["source"] == "et08" and not out["arm_manual_control"]
    assert out["arm_mode"] == 0 and out["swerve_epoch"] == 0 and out["gimbal_epoch"] > 0
    assert out["gantry_epoch"] == 0 and not out["gantry_manual_control"]
    assert out["arm_epoch"] == arm_selected[2] and out["arm_epoch"] > 0

    # Re-entering arm allocates a new generation; the lower clears/drops the
    # boundary reference tick and disables for one cycle on that generation.
    out = step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 180)
    assert out["arm_manual_control"] and out["arm_mode"] == ARM_TELEOP
    assert out["swerve_epoch"] == 0 and out["gimbal_epoch"] > 0
    assert out["gantry_epoch"] == 0 and not out["gantry_manual_control"]
    assert out["arm_epoch"] > arm_selected[2]

    # Same-tick deselect/reselect of swerve/gimbal between Manager updates:
    # swerve re-enters with a new epoch, gimbal keeps its hold epoch.
    out = step(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=1), 200)
    assert epochs_nonzero(out)
    swerve_before = epochs_of(out)
    model.receive_et08(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 210)
    model.receive_et08(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=1), 215)
    out = model.update(220)
    assert out["source"] == "et08"
    assert out["swerve_manual_control"] and out["gimbal_manual_control"]
    assert out["swerve_epoch"] > swerve_before[0]
    assert out["gimbal_epoch"] == swerve_before[1]
    assert out["arm_epoch"] > 0

    # Same-tick deselect/reselect of selected arm also allocates a new arm
    # generation instead of reusing the selected authorization.
    out = step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 240)
    assert out["arm_manual_control"]
    arm_before = epochs_of(out)
    model.receive_et08(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=1), 250)
    model.receive_et08(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 255)
    out = model.update(260)
    assert out["arm_manual_control"]
    assert out["arm_epoch"] > arm_before[2]
    assert out["swerve_epoch"] == 0 and out["gimbal_epoch"] > 0

    # Ordinary gamepad heartbeat keeps all four epoch fields stable (gantry
    # stays 0); a dropped disable frame is still revoked by the persistent
    # disable_seq, and fresh A gets all-new channel generations.
    gamepad_model = ManagerModel()
    gamepad_model.receive_gamepad(raw_gamepad(sequence=1), 0)
    gamepad_model.update(0)
    gamepad_model.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A), 20)
    gamepad_model.update(20)
    gamepad_model.receive_gamepad(raw_gamepad(sequence=3), 40)
    out = gamepad_model.update(40)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    gamepad_epoch = epochs_of(out)
    gamepad_model.receive_gamepad(raw_gamepad(sequence=4), 60)
    out = gamepad_model.update(60)
    assert epochs_of(out) == gamepad_epoch
    gamepad_model.receive_gamepad(raw_gamepad(sequence=6, disable_seq=1), 80)
    out = gamepad_model.update(80)
    assert out["source"] == "gamepad" and epochs_zero(out)
    gamepad_model.receive_gamepad(raw_gamepad(sequence=7), 100)
    out = gamepad_model.update(100)
    assert out["source"] == "gamepad" and epochs_zero(out)
    gamepad_model.receive_gamepad(raw_gamepad(sequence=8, buttons=gp.A, disable_seq=1), 120)
    out = gamepad_model.update(120)
    assert epochs_nonzero(out) and epochs_newer(out, gamepad_epoch)

    # Source switch clears old channel epochs on the neutral switch tick and
    # allocates new generations for the new source; no old channel is inherited.
    switch_model = ManagerModel()
    switch_model.priority = ["gamepad", "et08"]
    switch_model.receive_gamepad(raw_gamepad(sequence=1), 0)
    switch_model.update(0)
    switch_model.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A), 20)
    switch_model.update(20)
    switch_model.receive_gamepad(raw_gamepad(sequence=3), 40)
    out = switch_model.update(40)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    first_source = epochs_of(out)
    switch_model.receive_et08(raw_et08(sd=1, sa=2, sc=2, right_y=-160), 60)
    switch_model.receive_gamepad(raw_gamepad(sequence=4), 60)
    switch_model.priority = ["et08", "gamepad"]
    out = switch_model.update(60)
    assert out["source"] == "et08" and epochs_zero(out)
    switch_model.receive_et08(raw_et08(sd=2), 80)
    out = switch_model.update(80)
    assert out["source"] == "et08" and epochs_zero(out)
    switch_model.receive_et08(raw_et08(sd=2), 100)
    out = switch_model.update(100)
    assert out["source"] == "et08" and epochs_zero(out)
    switch_model.receive_et08(raw_et08(sd=1), 120)
    out = switch_model.update(120)
    assert out["source"] == "et08" and epochs_nonzero(out)
    assert epochs_newer(out, first_source)
    et08_switch = epochs_of(out)
    switch_model.priority = ["gamepad", "et08"]
    switch_model.receive_gamepad(raw_gamepad(sequence=5, buttons=gp.A), 140)
    out = switch_model.update(140)
    assert out["source"] == "gamepad" and epochs_zero(out)
    switch_model.receive_gamepad(raw_gamepad(sequence=6), 160)
    out = switch_model.update(160)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert epochs_newer(out, et08_switch)
    last_old_epochs = epochs_of(out)

    # Restart at a later monotonic time allocates strictly newer channel epochs
    # for every channel; old held A/disable_seq baseline is not replayed.
    restarted = ManagerModel()
    restarted.receive_gamepad(raw_gamepad(sequence=1, disable_seq=9, buttons=gp.A), 1000)
    out = restarted.update(1000)
    assert out["source"] == "gamepad" and epochs_zero(out)
    restarted.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A, disable_seq=9), 1020)
    out = restarted.update(1020)
    assert epochs_zero(out)
    restarted.receive_gamepad(raw_gamepad(sequence=3, disable_seq=9), 1040)
    restarted.receive_gamepad(raw_gamepad(sequence=4, buttons=gp.A, disable_seq=9), 1060)
    restarted.update(1060)
    out = restarted.update(1080)
    assert epochs_nonzero(out) and epochs_newer(out, last_old_epochs)
    assert all(out[key] not in last_old_epochs for key in EPOCH_KEYS[:3])
    assert out["gantry_epoch"] == 0
    print("通过 channel epochs：心跳稳定、取消选择、同拍重选、失能帧丢失、来源切换、重启、机械臂空闲锁定退出/重入")


def check_contract():
    def msg_field_names(path):
        fields = []
        for line in path.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or "=" in line:
                continue
            parts = line.split()
            if len(parts) == 2:
                fields.append(parts[1])
        return fields

    assert msg_field_names(INPUT_MSG) == [
        "header", "is_online", "receiver_session", "session", "sequence", "disable_seq",
        "buttons", "left_trigger", "right_trigger", "left_stick_x",
        "left_stick_y", "right_stick_x", "right_stick_y"]
    operator_msg = OPERATOR_COMMAND_MSG.read_text(encoding="utf-8")
    assert msg_field_names(OPERATOR_COMMAND_MSG) == [
        "header", "source", "swerve_manual_control", "gimbal_manual_control",
        "arm_manual_control", "gantry_manual_control",
        "arm_mode", "chassis_twist", "arm_twist", "gimbal_yaw_rate",
        "gantry_vx_ratio", "gantry_vy_ratio", "sequence", "swerve_epoch",
        "gimbal_epoch", "arm_epoch", "gantry_epoch"]
    for constant in (
            "ARM_LOCK=0", "ARM_GRAVITY=1", "ARM_TELEOP=2"):
        assert constant in operator_msg, constant
    assert msg_field_names(ENABLE_COMMAND_MSG) == [
        "session", "sequence", "swerve_epoch", "gimbal_epoch", "arm_epoch",
        "gantry_epoch"]
    old_global = "actuation" "_enabled"
    old_epoch = "enable" "_epoch"
    assert old_global not in operator_msg and old_epoch not in operator_msg
    assert old_global not in ENABLE_COMMAND_MSG.read_text(encoding="utf-8")

    consumer = (PROJECT / "src/Management/manager/src/manager_node.cpp").read_text(
        encoding="utf-8")
    for line in (
            '"/robot/command"', '"/robot/enable"',
            "enable_msg.session = session_;",
            "enable_msg.sequence = output.sequence;",
            "enable_msg.swerve_epoch = output.swerve_epoch;",
            "enable_msg.gimbal_epoch = output.gimbal_epoch;",
            "enable_msg.arm_epoch = output.arm_epoch;",
            "enable_msg.gantry_epoch = output.gantry_epoch;",
            "msg.sequence = output.sequence;",
            "msg.swerve_epoch = output.swerve_epoch;",
            "msg.gimbal_epoch = output.gimbal_epoch;",
            "msg.arm_epoch = output.arm_epoch;",
            "msg.gantry_epoch = output.gantry_epoch;",
            "msg.gantry_manual_control = output.gantry_manual_control;",
            "msg.gantry_vx_ratio = output.gantry_vx_ratio;",
            "msg.gantry_vy_ratio = output.gantry_vy_ratio;",
            "msg.header.frame_id = session_frame_;"):
        assert line in consumer, line
    for forbidden in (
            "enable_msg.gantry_manual_control", "enable_msg.gantry_vx_ratio",
            "enable_msg.gantry_vy_ratio"):
        assert forbidden not in consumer, forbidden
    assert (consumer.index("enable_publisher_->publish(enable_msg);") <
            consumer.index("command_publisher_->publish(msg);"))
    assert old_global not in consumer and old_epoch not in consumer

    core = (PROJECT / "src/Management/manager/src/manager_core.cpp").read_text(
        encoding="utf-8")
    for symbol in (
            "update_channel_epochs", "note_source_selection", "reentered_arm",
            "reset_channel_epochs", "kGantryChannel", "gantry_manual_control",
            "gantry_vx_ratio", "gantry_vy_ratio", "et08_handover_pending",
            "prev_et08_mode", "const bool et08_source = source == kSourceEt08;",
            "sticks_neutral"):
        assert symbol in core, symbol
    opcmd = (
        PROJECT /
        "src/Controller/common/operator_command/include/operator_command/operator_command.hpp"
    ).read_text(encoding="utf-8")
    for symbol in (
            "enum class GantryMode { Disabled, Velocity, Lock }",
            "resolve_gantry_mode", "gantry_manual_control",
            "gantry_vx_ratio", "gantry_vy_ratio",
            "message.arm_manual_control && message.gantry_manual_control",
            "message.gantry_vx_ratio < -1.0 || message.gantry_vx_ratio > 1.0",
            "message.gantry_vy_ratio < -1.0 || message.gantry_vy_ratio > 1.0",
            "message.gantry_vx_ratio != 0.0 || message.gantry_vy_ratio != 0.0"):
        assert symbol in opcmd, symbol
    # 仅在包含可选仿真源码的工作区检查仿真启动参数。
    if (PROJECT / "simulation/mujoco").is_dir():
        # Public launch/config contract: keyboard source is retained but not active.
        unknown = ["keyboard_subscription", "keyboard_callback", "/input/keyboard/raw"]
        launch = (PROJECT / "simulation/mujoco/launch/simulation.launch.py").read_text(encoding="utf-8")
        for token in unknown:
            assert token not in launch, token
        assert 'executable="gamepad_input"' in launch
        assert 'DeclareLaunchArgument("operator", default_value="false"' in launch
        assert 'DeclareLaunchArgument("gamepad", default_value="true"' in launch
        assert 'DeclareLaunchArgument("et08", default_value="false"' in launch
        assert "operator_controllers.yaml" not in launch
        assert not (PROJECT / "simulation/mujoco/config/operator_controllers.yaml").exists()
    assert (PROJECT / "src/Management/input/keyboard/src/keyboard_node.cpp").is_file()
    assert (PROJECT / "src/Management/input/keyboard/src/keyboard_mapper.cpp").is_file()
    print("通过 contract：Gamepad/Et08 输入、OperatorCommand/EnableCommand 字段、Manager 节点映射与 launch/config 约定")



def check_et08_contract_and_ticks():
    msg_fields = []
    for line in ET08_INPUT_MSG.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) == 2:
            msg_fields.append(parts[1])
    assert msg_fields == [
        "header", "rocker_r", "rocker_r1", "rocker_l", "rocker_l1",
        "sa", "sb", "sc", "sd", "is_online",
        "receiver_session", "disable_seq"], msg_fields
    producer = (PROJECT / "src/Management/input/et08/src/et08_node.cpp").read_text(encoding="utf-8")
    consumer = (PROJECT / "src/Management/manager/src/manager_node.cpp").read_text(encoding="utf-8")
    for line in (
        "msg.receiver_session = raw.receiver_session;",
        "msg.disable_seq = raw.disable_seq;",
        "msg.rocker_r = raw.sample.right_stick_x;",
        "msg.rocker_r1 = raw.sample.right_stick_y;",
        "msg.rocker_l = raw.sample.left_stick_x;",
        "msg.rocker_l1 = raw.sample.left_stick_y;",
    ):
        assert line in producer, line
    for line in (
        "raw.receiver_session = message.receiver_session;",
        "raw.disable_seq = message.disable_seq;",
        "raw.right_stick_x = message.rocker_r;",
        "raw.right_stick_y = message.rocker_r1;",
        "raw.left_stick_x = message.rocker_l;",
        "raw.left_stick_y = message.rocker_l1;",
    ):
        assert line in consumer, line

    model = ManagerModel()
    model.priority = ["et08"]

    def step(raw, t):
        model.receive_et08(raw, t)
        return model.update(t)

    out = step(raw_et08(sd=1, receiver_session=1, disable_seq=0), 0)
    assert out["source"] == ""
    out = step(raw_et08(sd=2, receiver_session=1, disable_seq=1), 20)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=2, receiver_session=1, disable_seq=1), 40)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=1, receiver_session=1, disable_seq=1), 60)
    assert out["source"] == "et08" and epochs_nonzero(out)
    epoch = epochs_of(out)

    # Dropped SD2: only the following deflected SD1 arrives with incremented count.
    out = step(raw_et08(sd=1, right_y=-160, receiver_session=1, disable_seq=2), 80)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=1, receiver_session=1, disable_seq=2), 100)
    assert out["source"] == "et08" and epochs_zero(out)

    # Restart missing first offline baseline: new session online SD1 revokes.
    out = step(raw_et08(sd=1, receiver_session=2, disable_seq=0), 120)
    assert out["source"] == "" and epochs_zero(out)
    out = step(raw_et08(sd=1, right_y=-671, receiver_session=1, disable_seq=2), 140)
    assert out["source"] == "" and epochs_zero(out)
    out = step(raw_et08(sd=2, receiver_session=2, disable_seq=1), 160)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=2, receiver_session=2, disable_seq=1), 180)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step(raw_et08(sd=1, receiver_session=2, disable_seq=1), 200)
    assert out["source"] == "et08" and epochs_nonzero(out)
    assert epochs_newer(out, epoch)

    # Same-cycle disable and recovery before one update cannot be overwritten.
    m2 = ManagerModel()
    m2.priority = ["et08"]
    m2.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=0), 0)
    assert m2.update(0)["source"] == ""
    m2.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=1), 20)
    m2.update(20)
    m2.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=1), 40)
    m2.update(40)
    m2.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=1), 60)
    out = m2.update(60)
    assert epochs_nonzero(out)
    ep2 = epochs_of(out)
    m2.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=2), 80)
    m2.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=2), 85)
    out = m2.update(90)
    assert out["source"] == "et08" and epochs_zero(out)
    m2.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=3), 120)
    m2.update(120)
    m2.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=3), 140)
    m2.update(140)
    m2.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=3), 160)
    out = m2.update(160)
    assert epochs_nonzero(out) and epochs_newer(out, ep2)

    # Unselected ET08 disable/restart does not interrupt active gamepad.
    guard = ManagerModel()
    guard.receive_gamepad(raw_gamepad(sequence=1), 0)
    guard.update(0)
    guard.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A), 20)
    guard.update(20)
    guard.receive_gamepad(raw_gamepad(sequence=3), 40)
    out = guard.update(40)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    gp_epoch = epochs_of(out)
    guard.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=0), 60)
    guard.receive_gamepad(raw_gamepad(sequence=4), 60)
    out = guard.update(60)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    guard.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=1), 80)
    guard.receive_gamepad(raw_gamepad(sequence=5), 80)
    out = guard.update(80)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert epochs_of(out) == gp_epoch
    guard.receive_et08(raw_et08(sd=1, receiver_session=2, disable_seq=0), 100)
    guard.receive_gamepad(raw_gamepad(sequence=6), 100)
    out = guard.update(100)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert epochs_of(out) == gp_epoch

    # Timeout expiry and zero-session fail closed.
    m3 = ManagerModel()
    m3.priority = ["et08"]
    m3.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=0), 0)
    m3.update(0)
    m3.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=1), 20)
    m3.update(20)
    m3.receive_et08(raw_et08(sd=2, receiver_session=1, disable_seq=1), 40)
    m3.update(40)
    m3.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=1), 60)
    assert epochs_nonzero(m3.update(60))
    out = m3.update(300)
    assert out["source"] == "" and epochs_zero(out)
    m3.receive_et08(raw_et08(sd=1, receiver_session=1, disable_seq=1), 320)
    out = m3.update(320)
    assert out["source"] == "" and epochs_zero(out)
    zero = ManagerModel()
    zero.priority = ["et08"]
    zero.receive_et08(raw_et08(sd=1, right_y=-160, receiver_session=0, disable_seq=5), 0)
    out = zero.update(0)
    assert out["source"] == "" and epochs_zero(out)
    print("通过 ET08 contract/ticks：消息字段与两端映射；SD2 丢失、重启、同周期、未选中、超时、零会话、四路 epochs")



def check_gantry():
    """Offline Manager model checks for ET08 Gantry manual mapping, handover,
    epoch retention/revocation and boundary behavior."""
    ARM_KEYS = ("arm_vx", "arm_vy", "arm_vz", "arm_wx", "arm_wy", "arm_wz")
    ARM_AND_GANTRY_KEYS = ARM_KEYS + ("gantry_vx_ratio", "gantry_vy_ratio")

    def make_et08_model():
        model = ManagerModel()
        model.priority = ["et08"]

        def step(raw, t):
            model.receive_et08(raw, t)
            return model.update(t)

        return model, step

    def enable_sa2(model, step):
        out = step(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=0), 0)
        assert out["source"] == ""
        out = step(raw_et08(sd=2, sa=2, sc=2, receiver_session=1, disable_seq=1), 20)
        assert out["source"] == "et08" and epochs_zero(out)
        out = step(raw_et08(sd=2, sa=2, sc=2, receiver_session=1, disable_seq=1), 40)
        assert out["source"] == "et08" and epochs_zero(out)
        out = step(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=1), 60)
        assert out["source"] == "et08" and epochs_nonzero(out)
        return out

    # Selection, axes, deadband, same-SA=1 epoch stability and SA=2 lock.
    model, step = make_et08_model()
    out = enable_sa2(model, step)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    sa2_arm_epoch = out["arm_epoch"]
    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 80)
    assert out["source"] == "et08"
    assert out["gantry_manual_control"] and not out["arm_manual_control"]
    assert out["arm_mode"] == 0
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] > 0 and out["gantry_epoch"] not in (
        out["swerve_epoch"], out["gimbal_epoch"], out["arm_epoch"])
    assert out["arm_epoch"] > sa2_arm_epoch
    assert out["swerve_epoch"] == 0 and out["gimbal_epoch"] > 0
    gantry_epoch = out["gantry_epoch"]
    arm_epoch = out["arm_epoch"]

    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                        right_x=-671, right_y=671), 100)
    assert close(out["gantry_vx_ratio"], 1.0)
    assert close(out["gantry_vy_ratio"], -1.0)
    assert out["gantry_epoch"] == gantry_epoch and out["arm_epoch"] == arm_epoch
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                        left_x=671, left_y=671), 120)
    assert out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                        right_x=40, right_y=-40), 140)
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0

    out = step(raw_et08(sd=1, sa=1, sc=2, receiver_session=1, disable_seq=1), 160)
    assert out["arm_manual_control"] and out["arm_mode"] == 1
    assert out["arm_epoch"] == arm_epoch and out["gantry_epoch"] == gantry_epoch
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    out = step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 180)
    assert out["arm_manual_control"] and out["arm_mode"] == ARM_TELEOP
    assert out["arm_epoch"] == arm_epoch and out["gantry_epoch"] == gantry_epoch
    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 200)
    assert out["gantry_manual_control"] and out["gantry_epoch"] == gantry_epoch
    assert out["arm_epoch"] == arm_epoch

    out = step(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=1,
                        right_y=-671), 220)
    assert out["swerve_manual_control"] and out["gimbal_manual_control"]
    assert close(out["chassis_vx"], 3.0)
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    assert out["arm_epoch"] == arm_epoch
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == gantry_epoch
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0

    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                        right_x=671, right_y=671), 240)
    assert out["source"] == "et08" and model.slot("et08").armed
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == gantry_epoch
    assert out["arm_epoch"] > arm_epoch
    arm_epoch2 = out["arm_epoch"]
    out = step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 260)
    assert out["gantry_manual_control"] and out["gantry_epoch"] == gantry_epoch
    assert out["arm_epoch"] == arm_epoch2
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0

    # Arm <-> Gantry handover requires neutral in the current mode.
    hm, hstep = make_et08_model()
    out = enable_sa2(hm, hstep)
    out = hstep(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 80)
    assert out["arm_manual_control"] and out["arm_mode"] == ARM_TELEOP
    assert close(out["arm_vx"], 0.2) and close(out["arm_vy"], 0.2)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    hand_arm_epoch = out["arm_epoch"]

    out = hstep(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 100)
    assert out["source"] == "et08" and hm.slot("et08").armed
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == 0 and out["arm_epoch"] == hand_arm_epoch
    out = hstep(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 120)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    out = hstep(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 140)
    assert out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["arm_epoch"] == hand_arm_epoch
    hand_gantry_epoch = out["gantry_epoch"]
    assert hand_gantry_epoch > 0
    out = hstep(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=-671, right_y=671), 160)
    assert close(out["gantry_vx_ratio"], 1.0)
    assert close(out["gantry_vy_ratio"], -1.0)
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert out["arm_epoch"] == hand_arm_epoch

    out = hstep(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 180)
    assert out["source"] == "et08" and hm.slot("et08").armed
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert out["arm_epoch"] == hand_arm_epoch
    out = hstep(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 200)
    assert out["arm_manual_control"] and out["arm_mode"] == ARM_TELEOP
    assert out["arm_vx"] == 0.0 and out["arm_vy"] == 0.0
    assert out["arm_epoch"] == hand_arm_epoch
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert not out["gantry_manual_control"]
    out = hstep(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 220)
    assert out["arm_manual_control"] and close(out["arm_vx"], 0.2)
    assert out["arm_epoch"] == hand_arm_epoch
    assert out["gantry_epoch"] == hand_gantry_epoch

    # Intermediate gears between two updates are observed frame by frame.
    hm.receive_et08(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                             right_x=671, right_y=671), 230)
    hm.receive_et08(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1,
                             right_x=671, right_y=671), 235)
    out = hm.update(240)
    assert out["source"] == "et08" and hm.slot("et08").armed
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert out["arm_epoch"] == hand_arm_epoch

    out = hstep(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 260)
    assert out["arm_manual_control"] and out["arm_vx"] == 0.0
    assert out["arm_epoch"] == hand_arm_epoch
    out = hstep(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 280)
    assert out["gantry_manual_control"] and out["gantry_epoch"] == hand_gantry_epoch
    out = hstep(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 300)
    assert out["gantry_manual_control"] and close(out["gantry_vx_ratio"], 1.0)
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert out["arm_epoch"] == hand_arm_epoch

    hm.receive_et08(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1,
                             right_x=671, right_y=671), 310)
    hm.receive_et08(raw_et08(sd=1, sa=1, sc=2, receiver_session=1, disable_seq=1,
                             right_x=671, right_y=671), 312)
    out = hm.update(320)
    assert out["source"] == "et08" and hm.slot("et08").armed
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert out["arm_epoch"] == hand_arm_epoch
    out = hstep(raw_et08(sd=1, sa=1, sc=2, receiver_session=1, disable_seq=1), 340)
    assert out["arm_manual_control"] and out["arm_mode"] == 1
    assert out["arm_epoch"] == hand_arm_epoch
    assert out["gantry_epoch"] == hand_gantry_epoch
    assert not out["gantry_manual_control"]

    # Unauthorized first selection, invalid SC, SA=3 and SD=3 fail closed.
    m2, step2 = make_et08_model()
    enable_sa2(m2, step2)
    out = step2(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 80)
    assert out["source"] == "et08" and m2.slot("et08").armed
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == 0
    assert not out["arm_manual_control"] and out["arm_mode"] == 0
    first_arm_epoch = out["arm_epoch"]
    assert first_arm_epoch > 0
    out = step2(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 100)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    out = step2(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 120)
    assert out["gantry_manual_control"] and out["gantry_epoch"] > 0
    assert out["arm_epoch"] == first_arm_epoch
    first_gantry_epoch = out["gantry_epoch"]

    out = step2(raw_et08(sd=1, sa=1, sc=0, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 140)
    assert out["source"] == "et08" and m2.slot("et08").armed
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == first_gantry_epoch
    assert out["arm_mode"] == 0 and not out["arm_manual_control"]
    for key in ARM_KEYS:
        assert out[key] == 0.0, key
    out = step2(raw_et08(sd=1, sa=1, sc=4, receiver_session=1, disable_seq=1), 160)
    assert not out["gantry_manual_control"]
    assert out["gantry_epoch"] == first_gantry_epoch
    assert out["arm_mode"] == 0 and out["arm_vx"] == 0.0
    out = step2(raw_et08(sd=1, sa=3, sc=3, receiver_session=1, disable_seq=1,
                         right_y=671), 180)
    assert out["source"] == "et08" and m2.slot("et08").armed
    assert not out["gantry_manual_control"] and not out["arm_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == first_gantry_epoch and out["arm_epoch"] > 0
    out = step2(raw_et08(online=True, sd=3, sa=1, sc=3, receiver_session=1,
                         disable_seq=1, right_y=671), 200)
    assert out["source"] == "et08" and epochs_zero(out)
    assert not out["gantry_manual_control"]
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert out["gantry_epoch"] == 0
    assert not m2.slot("et08").armed

    # SD2 release, reauth selection rule, disable event, timeout and new epochs.
    m3, step3 = make_et08_model()
    out = enable_sa2(m3, step3)
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 80)
    assert out["gantry_manual_control"] and out["gantry_epoch"] > 0
    old_g = out["gantry_epoch"]
    old_a = out["arm_epoch"]
    out = step3(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 100)
    assert not out["arm_manual_control"] and m3.slot("et08").armed
    out = step3(raw_et08(sd=2, sa=1, sc=3, receiver_session=1, disable_seq=1), 120)
    assert out["source"] == "et08" and epochs_zero(out)
    assert not m3.slot("et08").armed
    out = step3(raw_et08(sd=2, sa=2, sc=2, receiver_session=1, disable_seq=1), 140)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step3(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=1), 160)
    assert out["source"] == "et08" and epochs_nonzero(out)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    assert out["arm_epoch"] > old_a
    reauth_a = out["arm_epoch"]
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1,
                         right_x=671, right_y=671), 180)
    assert out["source"] == "et08" and m3.slot("et08").armed
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    assert out["gantry_vx_ratio"] == 0.0 and out["gantry_vy_ratio"] == 0.0
    assert not out["arm_manual_control"] and out["arm_epoch"] > reauth_a
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 200)
    assert out["gantry_manual_control"] and out["gantry_epoch"] > old_g
    new_g = out["gantry_epoch"]
    assert new_g != old_g
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=2), 220)
    assert out["source"] == "et08" and epochs_zero(out)
    assert not m3.slot("et08").armed
    out = step3(raw_et08(sd=2, sa=1, sc=3, receiver_session=1, disable_seq=2), 240)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step3(raw_et08(sd=2, sa=1, sc=3, receiver_session=1, disable_seq=2), 260)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=2), 280)
    assert out["gantry_manual_control"] and out["gantry_epoch"] > new_g
    last_g = out["gantry_epoch"]
    out = m3.update(500)
    assert out["source"] == "" and epochs_zero(out)
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=2), 520)
    assert out["source"] == "" and epochs_zero(out)
    out = step3(raw_et08(sd=2, sa=1, sc=3, receiver_session=1, disable_seq=2), 540)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step3(raw_et08(sd=2, sa=1, sc=3, receiver_session=1, disable_seq=2), 560)
    assert out["source"] == "et08" and epochs_zero(out)
    out = step3(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=2), 580)
    assert out["source"] == "et08" and out["gantry_manual_control"]
    assert out["gantry_epoch"] > last_g

    # Source switch clears gantry and resets the handover wait state.
    sw = ManagerModel()
    sw.priority = ["gamepad", "et08"]
    sw.receive_gamepad(raw_gamepad(sequence=1), 0)
    sw.update(0)
    sw.receive_gamepad(raw_gamepad(sequence=2, buttons=gp.A), 20)
    sw.update(20)
    sw.receive_gamepad(raw_gamepad(sequence=3), 40)
    out = sw.update(40)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    sw.receive_et08(raw_et08(sd=1, sa=2, sc=2, right_y=-160,
                             receiver_session=1, disable_seq=1), 60)
    sw.receive_gamepad(raw_gamepad(sequence=4), 60)
    sw.priority = ["et08", "gamepad"]
    out = sw.update(60)
    assert out["source"] == "et08" and epochs_zero(out)
    sw.receive_et08(raw_et08(sd=2, sa=2, sc=2,
                             receiver_session=1, disable_seq=2), 80)
    out = sw.update(80)
    assert out["source"] == "et08" and epochs_zero(out)
    sw.receive_et08(raw_et08(sd=2, sa=2, sc=2,
                             receiver_session=1, disable_seq=2), 100)
    out = sw.update(100)
    assert out["source"] == "et08" and epochs_zero(out)
    sw.receive_et08(raw_et08(sd=1, sa=2, sc=2,
                             receiver_session=1, disable_seq=2), 120)
    out = sw.update(120)
    assert out["source"] == "et08" and epochs_nonzero(out)

    def sw_step(raw, t):
        sw.receive_et08(raw, t)
        return sw.update(t)

    out = sw_step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=2), 140)
    assert out["gantry_manual_control"] and out["gantry_epoch"] > 0
    sw_g = out["gantry_epoch"]
    out = sw_step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=2,
                           right_x=671, right_y=671), 160)
    assert not out["arm_manual_control"] and sw.slot("et08").armed
    assert out["gantry_epoch"] == sw_g
    sw.receive_gamepad(raw_gamepad(sequence=5, buttons=gp.A), 180)
    sw.priority = ["gamepad", "et08"]
    out = sw.update(180)
    assert out["source"] == "gamepad" and epochs_zero(out)
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0
    assert not sw.et08.et08_handover_pending and not sw.et08.armed
    sw.receive_gamepad(raw_gamepad(sequence=6), 200)
    out = sw.update(200)
    assert out["source"] == "gamepad" and epochs_nonzero(out)
    assert out["gantry_epoch"] == 0 and not out["gantry_manual_control"]
    sw.receive_et08(raw_et08(sd=2, sa=2, sc=2, right_y=-160,
                             receiver_session=1, disable_seq=2), 220)
    sw.receive_gamepad(raw_gamepad(sequence=7), 220)
    sw.priority = ["et08", "gamepad"]
    out = sw.update(220)
    assert out["source"] == "et08" and epochs_zero(out)
    out = sw_step(raw_et08(sd=2, sa=2, sc=2, receiver_session=1, disable_seq=2), 240)
    assert out["source"] == "et08" and epochs_zero(out)
    out = sw_step(raw_et08(sd=2, sa=2, sc=2, receiver_session=1, disable_seq=2), 260)
    assert out["source"] == "et08" and epochs_zero(out)
    out = sw_step(raw_et08(sd=1, sa=2, sc=2, receiver_session=1, disable_seq=2), 280)
    assert out["source"] == "et08" and epochs_nonzero(out)
    out = sw_step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=2), 300)
    assert out["gantry_manual_control"] and out["gantry_epoch"] > sw_g
    assert out["gantry_epoch"] != sw_g

    # Exact upper generation succeeds for gantry allocation; one past fails
    # closed and clears every epoch and the global enable.
    exact = ManagerModel()
    exact.priority = ["et08"]

    def exact_step(raw, t):
        exact.receive_et08(raw, t)
        return exact.update(t)

    out = exact_step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=0), 0)
    assert out["source"] == ""
    out = exact_step(raw_et08(sd=2, sa=1, sc=1, receiver_session=1, disable_seq=1), 20)
    assert out["source"] == "et08" and epochs_zero(out)
    out = exact_step(raw_et08(sd=2, sa=1, sc=1, receiver_session=1, disable_seq=1), 40)
    assert out["source"] == "et08" and epochs_zero(out)
    out = exact_step(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 60)
    assert out["source"] == "et08" and out["arm_epoch"] > 0
    exact_arm_epoch = out["arm_epoch"]
    assert out["gantry_epoch"] == 0
    exact.last_epoch = MAX_EPOCH - 1
    out = exact_step(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 80)
    assert exact.slot("et08").armed and out["gantry_manual_control"]
    assert out["gantry_epoch"] == MAX_EPOCH
    assert out["arm_epoch"] == exact_arm_epoch

    over = ManagerModel()
    over.priority = ["et08"]
    out = over.receive_et08(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=0), 0)
    out = over.update(0)
    over.receive_et08(raw_et08(sd=2, sa=1, sc=1, receiver_session=1, disable_seq=1), 20)
    over.update(20)
    over.receive_et08(raw_et08(sd=2, sa=1, sc=1, receiver_session=1, disable_seq=1), 40)
    over.update(40)
    over.receive_et08(raw_et08(sd=1, sa=1, sc=1, receiver_session=1, disable_seq=1), 60)
    out = over.update(60)
    assert out["source"] == "et08" and out["arm_epoch"] > 0
    over.last_epoch = MAX_EPOCH
    over.receive_et08(raw_et08(sd=1, sa=1, sc=3, receiver_session=1, disable_seq=1), 80)
    out = over.update(80)
    assert out["source"] == "et08" and epochs_zero(out)
    assert not over.slot("et08").armed
    assert not out["gantry_manual_control"] and out["gantry_epoch"] == 0

    print("通过 gantry：ET08 SA=1 SC=3 映射/正负与死区/左杆隔离、互斥与无效 SC、"
          "首次选中回中、arm/gantry 交接未回中锁姿/锁位与当前档回中、跨档观察、"
          "同一 SA=1 epoch 连续与 SA=2 保留、SD2/禁用/超时/切源撤销与重选新代、"
          "精确上限与溢出 fail closed")


def main():
    check_protocol()
    check_stream()
    check_mapping()
    check_manager()
    check_sender_losses()
    check_channel_epochs()
    check_contract()
    check_et08_contract_and_ticks()
    check_gantry()
    print("通过：离线手柄协议/映射/仲裁/来源丢失示例（无需硬件、网络或构建）")


if __name__ == "__main__":
    main()
