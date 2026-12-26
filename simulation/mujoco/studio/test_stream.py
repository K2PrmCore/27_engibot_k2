"""Exercise the live snapshot reader on Windows without opening a window."""

import unittest

from windows_viewer import Stream, mujoco, np, state_indices


LABEL = "time,qpos,qvel|chassis_free_joint:0:0:0|b:3:7:6|a:3:8:7"


class StreamTest(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string("""
            <mujoco><worldbody><body>
                <freejoint name="chassis_free_joint"/><geom size=".1"/>
                <body><joint name="a"/><geom size=".1"/></body>
                <body><joint name="b"/><geom size=".1"/></body>
            </body></worldbody></mujoco>""")
        self.stream = Stream(self.model)
        self.indices = state_indices(self.model, LABEL)
        self.raw = [0, 1, 2, 3, 1, 0, 0, 0, 20, 10, *range(6), 4, 3]

    def test_joint_order(self):
        self.stream.push(1, self.indices, self.raw)
        _, state = self.stream.sample(2)
        np.testing.assert_equal(state[7:9], [10, 20])
        np.testing.assert_equal(state[-2:], [3, 4])

    def test_interpolation_and_hold(self):
        self.stream.push(1, self.indices, self.raw)
        self.raw[0], self.raw[1], self.raw[4] = 0.01, 3, -1
        self.stream.push(1.01, self.indices, self.raw)
        t, state = self.stream.sample(1.020)
        self.assertAlmostEqual(t, 0.005)
        self.assertAlmostEqual(state[0], 2)
        np.testing.assert_allclose(state[3:7], [1, 0, 0, 0])
        self.assertEqual(self.stream.sample(3)[1][0], 3)

    def test_reset_and_reconnect(self):
        self.stream.push(1, self.indices, self.raw)
        self.raw[0], self.raw[1] = 0.01, 5
        self.stream.push(2, self.indices, self.raw)
        self.assertEqual(self.stream.sample(2)[1][0], 5)
        self.raw[0], self.raw[1] = 0, 6
        self.stream.push(2.01, self.indices, self.raw)
        self.assertEqual(self.stream.sample(2.01)[1][0], 6)

    def test_invalid_snapshot(self):
        for label in (LABEL.replace("b:3:7", "b:3:8"), LABEL.replace("a:3", "a:2")):
            with self.assertRaises(ValueError):
                state_indices(self.model, label)
        for values in (self.raw[:-1], [float("nan"), *self.raw[1:]], [0] * len(self.raw)):
            with self.assertRaises(ValueError):
                self.stream.push(1, self.indices, values)

    def test_keyboard_status_is_not_interpolated(self):
        for t, armed in ((0, False), (0.01, True)):
            self.raw[0] = t
            self.stream.push(t, self.indices, {"state": self.raw, "keyboard": ["", armed]})
        self.assertEqual(self.stream.sample(0.01)[0], 0)
        self.assertEqual(self.stream.keyboard_status, ("", True))


if __name__ == "__main__":
    unittest.main()
