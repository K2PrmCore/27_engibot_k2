"""Offline replay checks using the actual SQLite writer. No ROS or GUI."""

from array import array
from contextlib import closing
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch

from preview_model import live_xml, recorded_suspension
from recording import Recorder
from replay import Playback, Recording, mujoco, np, open_recording, replay_model


class ReplayTest(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string("""
            <mujoco><worldbody><body><freejoint name="chassis_free_joint"/><geom size=".1"/>
                <body><joint name="a"/><geom size=".1"/></body>
                <body><joint name="b"/><geom size=".1"/></body>
            </body></worldbody></mujoco>""")
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        writer = Recorder(root=self.root)
        label = "time,qpos,qvel|chassis_free_joint:0:0:0|b:3:7:6|a:3:8:7"
        for t, x, sign in ((10., 0., 1.), (10.02, 2., -1.), (11., 5., 1.)):
            raw = array("d", [t, x, 0, 0, sign, 0, 0, 0, 20, 10, *range(6), 4, 3])
            writer.frame(t, label, raw)
            writer.keyboard({"W"} if x == 0 else set(), "FOCUS" if x == 5 else "")
        writer.close()
        self.assertIsNone(writer.error)
        self.db = open_recording(writer.path)
        self.addCleanup(self.db.close)
        self.recording = Recording(self.db, self.model)

    def test_recording_read_only(self):
        self.assertEqual(recorded_suspension(self.db), "rigid")
        self.assertEqual(live_xml("rigid").name, "rmuc_2027_live.xml")
        with self.assertRaises(sqlite3.OperationalError):
            self.db.execute("DELETE FROM frames")
        missing = self.root / "missing.sqlite3"
        with self.assertRaises(sqlite3.OperationalError), closing(open_recording(missing)):
            self.fail("不应创建缺失的记录")
        self.assertFalse(missing.exists())

    def test_suspension_recording(self):
        writer = Recorder(root=self.root / "gas")
        label = "time,qpos,qvel|chassis_free_joint:0:0:0|a:3:7:6|front_left_suspension_joint:2:8:7"
        for t, q in ((0., -0.001), (0.02, 0.005)):
            writer.frame(t, label, array("d", [t, 0, 0, 0, 1, 0, 0, 0, 10, q, *range(6), 4, 0.3]))
        writer.close()
        self.assertIsNone(writer.error)
        with closing(open_recording(writer.path)) as db, patch("preview_model.OUTPUT", self.root):
            self.assertEqual(recorded_suspension(db), "gas")
            (self.root / "rmuc_2027_live_gas.xml").write_text("""
                <mujoco><worldbody><body><freejoint name="chassis_free_joint"/><geom size=".1"/>
                    <body><joint name="front_left_suspension_joint" type="slide"/><geom size=".1"/></body>
                    <body><joint name="a"/><geom size=".1"/></body>
                </body></worldbody></mujoco>""", encoding="utf-8")
            rec = Recording(db, replay_model(db))
            _, state = rec.sample(0.01)
            np.testing.assert_allclose(state[7:9], [0.002, 10])
            np.testing.assert_allclose(state[-2:], [0.3, 4])

    def test_interpolation_gap_and_seek(self):
        self.assertAlmostEqual(self.recording.duration, 1.)
        t, state = self.recording.sample(0.01)
        self.assertAlmostEqual(t, 10.01)
        np.testing.assert_allclose(state[:9], [1, 0, 0, 1, 0, 0, 0, 10, 20])
        np.testing.assert_equal(state[-2:], [3, 4])
        self.assertEqual(self.recording.sample(0.5)[0], 10.02)
        self.assertEqual(self.recording.sample(1)[0], 11.)
        self.assertEqual(self.recording.sample(0)[0], 10.)

    def test_recorded_keys_follow_seek(self):
        self.assertEqual(self.recording.keys_at(0.01), "W")
        self.assertEqual(self.recording.keys_at(1), "Offline")
        self.assertEqual(self.recording.keys_at(0.05), "-")

    def test_pause_speed_end_and_restart(self):
        p = Playback(10., 2., 0.5)
        p.advance(5.)
        p.advance(7.)
        self.assertEqual(p.elapsed, 3.)
        p.toggle()
        p.advance(20.)
        self.assertEqual(p.elapsed, 3.)
        p.seek(9.)
        p.adjust_speed(2.)
        p.toggle()
        p.advance(21.)
        self.assertTrue(p.paused)
        self.assertEqual(p.elapsed, p.duration)
        p.toggle()
        self.assertFalse(p.paused)
        self.assertEqual(p.elapsed, 0.)
        for start, speed in ((-1, 1), (0, 0), (0, float("nan"))):
            with self.assertRaises(ValueError):
                Playback(1., start, speed)


if __name__ == "__main__":
    unittest.main()
