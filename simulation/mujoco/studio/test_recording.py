"""Offline checks of storage, backpressure and closing a run."""

from array import array
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from recording import Recorder


LABEL = "time,qpos,qvel|chassis_free_joint:0:0:0"


def pose(t):
    return array("d", [t, 1, 2, 3, 1, 0, 0, 0, *range(6)])


class RecorderTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def test_drive_settings_use_named_backend_columns(self):
        fields = ("time,front_right_steer_load_nm,front_left_steer_load_nm,control_count,"
                  "rear_right_steer_load_nm,rear_left_steer_load_nm")
        r = Recorder(self.root, control_rate_hz=125, mhe=True, mhe_correction="parameters_only")
        r.frame(1, LABEL, pose(1))
        r.physics(SimpleNamespace(data=array("d", [1, -.012, .017, 2, .004, 0]),
                                  layout=SimpleNamespace(dim=[SimpleNamespace(label=fields)])))
        r.close()
        self.assertIsNone(r.error)
        with closing(sqlite3.connect(r.path)) as db:
            meta = {k: json.loads(v) for k, v in db.execute("SELECT * FROM metadata")}
        self.assertEqual(meta["control_rate_hz"], 125)
        self.assertIs(meta["mhe"], True)
        self.assertEqual(meta["mhe_correction"], "parameters_only")
        self.assertEqual(meta["steer_load_nm"], [.017, 0., .004, -.012])

    def test_capture_and_close(self):
        r = Recorder(self.root)
        r.keyboard({"E"}, "")
        data = pose(1)
        r.frame(1, LABEL, data)
        data[1] = 7
        for sequence in range(3):
            r.manager(dict(sequence=sequence, armed=True))
            r.keyboard({"W", "A"}, "")
        r.keyboard(None, "FOCUS")
        msg = SimpleNamespace(data=array("d", [1, 35]),
                              layout=SimpleNamespace(dim=[SimpleNamespace(label="time,collision_peak_n")]))
        r.physics(msg)
        r.frame(1.01, LABEL, pose(1.01))
        r.close()
        self.assertIsNone(r.error)
        self.assertFalse(list(self.root.glob("*.partial")))
        with closing(sqlite3.connect(r.path)) as db:
            meta = {k: json.loads(v) for k, v in db.execute("SELECT * FROM metadata")}
            self.assertTrue(meta["closed"])
            self.assertEqual(meta["physics_layout"], "time,collision_peak_n")
            self.assertEqual(db.execute("SELECT state FROM frames ORDER BY id").fetchone()[0],
                             pose(1).tobytes())
            self.assertEqual(db.execute("SELECT keys,reason FROM keyboard ORDER BY id").fetchall(),
                             [("A W", ""), ("", "FOCUS")])
            self.assertEqual(db.execute("SELECT count(*) FROM manager").fetchone()[0], 1)
            self.assertEqual(db.execute("SELECT count(*) FROM physics").fetchone()[0], 1)

    def test_reset_splits_recording_and_skips_duplicate_time(self):
        r = Recorder(self.root)
        for t in (10., 10., 11., 0., 1.):
            r.frame(t, LABEL, pose(t))
        r.close()
        self.assertIsNone(r.error)
        runs = []
        for path in sorted(self.root.glob("*.sqlite3")):
            with closing(sqlite3.connect(path)) as db:
                runs.append([t for t, in db.execute("SELECT t FROM frames ORDER BY id")])
        self.assertEqual(runs, [[10., 11.], [0., 1.]])

    def test_late_geometry_table_survives_reset(self):
        r = Recorder(self.root)
        msg = SimpleNamespace(layout=SimpleNamespace(dim=[SimpleNamespace(label="time,collision_geom_a")]))
        for t in (1., 2., 0.):
            r.frame(t, LABEL, pose(t))
            if t == 2.:
                r.geometry_names(SimpleNamespace(data="ground_south\nfront_left_wheel_collision"))
            msg.data = array("d", [t, 0])
            r.physics(msg)
        r.close()
        self.assertIsNone(r.error)
        runs = list(self.root.glob("*.sqlite3"))
        self.assertEqual(len(runs), 2)
        for path in runs:
            with closing(sqlite3.connect(path)) as db:
                meta = dict(db.execute("SELECT * FROM metadata"))
                self.assertEqual(json.loads(meta["geom_names"]), ["ground_south", "front_left_wheel_collision"])

    def test_blocked_disk_drops_instead_of_waiting(self):
        ready = Event()
        writer = Recorder._write

        def stalled(recorder):
            ready.wait(timeout=1)
            writer(recorder)

        with patch.object(Recorder, "_write", stalled):
            r = Recorder(self.root, capacity=2)
            for t in range(8):
                r.frame(t, LABEL, pose(t))
            ready.set()
            r.close()
        with closing(sqlite3.connect(r.path)) as db:
            self.assertEqual(db.execute("SELECT count(*) FROM frames").fetchone()[0], 2)
            self.assertEqual(dict(db.execute("SELECT * FROM metadata"))["dropped"], "6")

    def test_failed_disk_does_not_raise_in_bridge(self):
        target = self.root / "blocked"
        target.touch()
        r = Recorder(target)
        r.frame(0, LABEL, pose(0))
        r.close()
        self.assertIsNotNone(r.error)
        self.assertFalse(r.thread.is_alive())

    def test_no_snapshot_no_empty_run(self):
        r = Recorder(self.root)
        r.close()
        self.assertEqual(list(self.root.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
