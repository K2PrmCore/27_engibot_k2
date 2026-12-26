"""Offline Studio keyboard checks. No ROS graph, control messages or window."""

import copy
import math
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from keyboard import KeyboardInput, gamepad_state, pad


class KeyboardTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.packets = []
        self.node.create_publisher.return_value.publish.side_effect = (
            lambda message: self.packets.append(copy.copy(message)))
        interface = SimpleNamespace(InputState=lambda: SimpleNamespace(header=SimpleNamespace()))
        with patch.dict(sys.modules, {"engibot_interfaces.msg": interface}):
            self.keys = KeyboardInput(self.node)
        self.node.create_publisher.assert_called_once_with(interface.InputState, "/input/gamepad/raw", 1)

    def test_axes_and_modes(self):
        forward = gamepad_state({"W"})
        diagonal = gamepad_state({"W", "A", "J"})
        self.assertGreater(forward.left_stick_y, 0)
        self.assertLess(diagonal.left_stick_x, 0)
        self.assertGreater(diagonal.right_stick_x, 0)
        self.assertAlmostEqual(math.hypot(diagonal.left_stick_x, diagonal.left_stick_y),
                               forward.left_stick_y, delta=1)
        self.assertGreater(gamepad_state({"Shift", "W"}).left_stick_y, forward.left_stick_y)
        self.assertEqual(gamepad_state(set("WASDJL")), pad.GamepadState(connected=True))
        for key, button in (("N1", pad.DPAD_LEFT), ("N4", pad.DPAD_UP), ("Y", pad.Y)):
            self.assertEqual(gamepad_state({key}).buttons, button)

    def test_neutral_enable_pulse_and_cancel(self):
        with patch("keyboard.time.monotonic", return_value=1.0) as clock:
            for keys in (set(), {"W", "E"}, {"E"}, set(), {"E"}, set()):
                self.keys.update(keys)
            self.assertEqual([p.buttons for p in self.packets], [0, 0, 0, 0, pad.A, pad.A])
            clock.return_value += 0.07
            self.keys.update({"W"})
            self.assertGreater(self.packets[-1].left_stick_y, 0)
            self.keys.update({"E"})
            self.keys.update({"Space", "W"})
            self.assertEqual(self.packets[-1].buttons, pad.B)
            self.assertEqual(self.packets[-1].left_stick_y, 0)
            self.assertEqual(self.packets[-1].disconnect_seq, 1)

    def test_focus_and_reconnect(self):
        for keys in (set(), {"W"}, None, {"E"}, set(), {"E"}):
            self.keys.update(keys)
        offline = self.packets[2]
        self.assertFalse(offline.is_online)
        self.assertEqual(offline.left_stick_y, 0)
        self.assertEqual(offline.disconnect_seq, 1)
        self.assertEqual(self.packets[3].buttons, 0)
        self.assertEqual(self.packets[5].buttons, pad.A)
        self.assertEqual([p.packet_sequence for p in self.packets], list(range(1, 7)))

    def test_pipe_framing_and_stalled_stream(self):
        reads = [b"K2_KEYS 1.0 ", b"W\r\n", BlockingIOError(), b"K2_KEYS 1.0 E\n",
                 b"K2_KEYS 2.0 W\nK2_KEYS 2.0 off\n"]
        with patch("keyboard.os.read", side_effect=reads), patch("keyboard.time.monotonic") as clock:
            pipe = Mock()
            clock.return_value = 1
            self.keys.poll(pipe, 1)
            self.assertFalse(self.packets)
            self.keys.poll(pipe, 1)
            self.assertGreater(self.packets[-1].left_stick_y, 0)
            clock.return_value = 1.16
            self.keys.poll(pipe, 1)
            self.assertFalse(self.packets[-1].is_online)
            self.keys.poll(pipe, 2)
            self.assertFalse(self.packets[-1].is_online)
            self.keys.poll(pipe, 2)
            self.assertFalse(self.packets[-1].is_online)
            self.assertEqual(self.packets[-1].disconnect_seq, 2)


if __name__ == "__main__":
    unittest.main()
