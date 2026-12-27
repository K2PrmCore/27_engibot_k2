"""Exercise the crossing trial with synthetic snapshots, without ROS."""

from io import BytesIO, StringIO
import json
import math
import unittest

from ridge_trial import run


def stream(*, arm=True, crossing=True, dropout=False):
    frames = StringIO()
    frames.write("time,qpos,qvel|chassis_free_joint:0:0:0\n")
    for step in range(112):
        t = step / 10
        armed = arm and 41 <= step < 106 and not (dropout and step >= 75)
        y = (-1 if step < 80 else 1) if crossing else 0
        angle = math.radians(179 if step < 80 else -179)
        state = [t, 9.7, y, 0, math.cos(angle / 2), 0, 0, math.sin(angle / 2),
                 0, 0, 0, 0, 0, -0.75 if step == 80 else 0.99 if step == 50 else 0]
        frames.write(json.dumps({"state": state, "keyboard": ["", armed]}) + "\n")
    frames.seek(0)
    return frames


class RidgeTrialTest(unittest.TestCase):
    def test_crossing_and_heading_wrap(self):
        output = BytesIO()
        summary = run(stream(), output)
        self.assertIn("0.750 rad/s", summary)
        self.assertIn("2.00°", summary)
        keys = [line.split() for line in output.getvalue().splitlines()]
        self.assertTrue(all(row[0] == b"K2_KEYS" for row in keys))
        pressed = [b" ".join(row[2:]) for row in keys if len(row) >= 3]
        self.assertEqual(list(dict.fromkeys(pressed)), [b"E", b"S A", b"A", b"D", b"X"])
        self.assertAlmostEqual(pressed.count(b"D") / 10, 3.1, delta=0.11)

    def test_no_motion_before_confirmation(self):
        output = BytesIO()
        with self.assertRaisesRegex(RuntimeError, "未确认键盘使能"):
            run(stream(arm=False), output)
        self.assertNotIn(b" A\n", output.getvalue())
        self.assertNotIn(b" D\n", output.getvalue())

    def test_invalid_run(self):
        with self.assertRaisesRegex(RuntimeError, "未完成跨坡"):
            run(stream(crossing=False), BytesIO())
        with self.assertRaisesRegex(RuntimeError, "失能"):
            run(stream(dropout=True), BytesIO())


if __name__ == "__main__":
    unittest.main()
