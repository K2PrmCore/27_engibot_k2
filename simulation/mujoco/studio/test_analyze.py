"""Exercise the drive analyzer with in-memory recordings, without ROS or MuJoCo."""

from contextlib import nullcontext
import csv
import io
import json
import math
from pathlib import Path
import sqlite3
import struct
import unittest
from unittest.mock import patch

from analyze import format_summary, layout, summarize
from recording import COLUMNS, metadata


LABEL = "time,qpos,qvel|joint_1:3:8:7|chassis_free_joint:0:0:0|front_left_wheel2steer_joint:3:7:6"


class AnalyzeTest(unittest.TestCase):
    def setUp(self):
        self.db = sqlite3.connect(":memory:")
        self.addCleanup(self.db.close)
        self.db.execute("CREATE TABLE metadata(key TEXT PRIMARY KEY, value TEXT)")
        for table, columns in COLUMNS.items():
            self.db.execute(f"CREATE TABLE {table}(id INTEGER PRIMARY KEY,t REAL,wall REAL,{columns})")
        metadata(self.db, version=1, layout=LABEL, dropped=3)

    def frame(self, t, y, vy=1.):
        # At yaw +90 degrees, world +Y corresponds to body +X.
        h = math.sqrt(0.5)
        blob = struct.pack("<18d", t, 0., y, 0., h, 0., 0., h, 11., 12.,
                           0., vy, 0., 0., 0., 0.5, 21., 22.)
        self.db.execute("INSERT INTO frames VALUES(NULL,?,?,?)", (t, 2*t, blob))

    def read(self, ridge=False):
        self.db.commit()
        output = io.StringIO()
        with (patch("analyze.sqlite3.connect", return_value=self.db) as connect,
              patch.object(Path, "open", return_value=nullcontext(output))):
            stats = summarize("drive.sqlite3", "drive.csv", ridge=ridge)
            self.assertTrue(connect.call_args.args[0].endswith("?mode=ro"))
        json.dumps(stats, allow_nan=False)
        self.assertIn("里程", format_summary(stats))
        return stats, list(csv.DictReader(output.getvalue().splitlines()))

    def test_orientation_ages_gaps_and_modes(self):
        for t, y in [(0., 0.), (0.01, 0.01), (0.02, 0.02), (0.03, 0.03), (1., 20.)]:
            self.frame(t, y)
        self.db.execute("INSERT INTO keyboard VALUES(NULL,0,0.01,'W','')")
        self.db.execute("INSERT INTO commands(wall,mode,vx,vy,wz) VALUES (0.01,2,1,0,0.5)")
        self.db.execute("INSERT INTO commands(wall,mode,vx,vy,wz) VALUES (0.05,0,0,0,0)")
        self.db.execute("INSERT INTO commands(wall,mode,vx,vy,wz) VALUES (0.10,2,1,0,0.5)")
        for wall, armed in [(0.01, True), (0.03, False), (0.05, True)]:
            self.db.execute("INSERT INTO manager(wall,status) VALUES(?,?)",
                            (wall, json.dumps({"armed": armed, "scene": 1})))
        stats, rows = self.read()
        self.assertAlmostEqual(stats["distance_m"], 0.03)
        self.assertEqual(stats["realtime_factor"], 0.5)
        self.assertEqual(stats["breaks"], 1)
        self.assertEqual(stats["dropped"], 3)
        self.assertEqual(len(stats["transitions"]), 3)
        self.assertAlmostEqual(stats["armed_s"], 1.97)
        self.assertEqual(stats["tracking_frames"], 1)
        self.assertAlmostEqual(stats["velocity_rmse_mps"], 0)
        self.assertAlmostEqual(stats["wz_rmse_rad_s"], 0)
        self.assertEqual([r["target_vx"] for r in rows], ["", "1.0", "", "", ""])
        self.assertEqual(rows[1]["keys"], "W")
        self.assertEqual(rows[1]["joint_1_rad"], "12.0")
        self.assertEqual(rows[1]["front_left_wheel2steer_joint_rad_s"], "21.0")
        self.assertEqual(rows[-1]["accel_mps2"], "")
        self.assertEqual(stats["physics_frames"], 0)
        self.assertNotIn("suspension_m", stats)

    def test_suspension_travel_and_units_follow_layout(self):
        metadata(self.db, layout=LABEL + "|front_left_suspension_joint:2:10:9|rear_right_suspension_joint:2:9:8")
        for t, fl, rr in [(0., -.003, .004), (.01, .001, .002), (.02, .007, -.006)]:
            blob = struct.pack("<22d", t, 0., 0., 0., 1., 0., 0., 0., 11., 12., rr, fl,
                               0., 1., 0., 0., 0., 0.5, 21., 22., .2, -.3)
            self.db.execute("INSERT INTO frames VALUES(NULL,?,?,?)", (t, 2*t, blob))
        self.db.execute("INSERT INTO keyboard(t,wall,keys) VALUES (0.,0.,'D'),(.02,.04,'')")
        stats, rows = self.read(ridge=True)
        self.assertEqual(stats["suspension_m"], {"front_left": (-.003, .007), "rear_right": (-.006, .004)})
        self.assertIn("rear_right [-6.00, 4.00]", format_summary(stats))
        self.assertIn("front_left [-3.00, 1.00]", stats["ridge"])
        self.assertIn("rear_right [2.00, 4.00]", stats["ridge"])
        self.assertEqual(rows[0]["front_left_suspension_joint_m"], "-0.003")
        self.assertEqual(rows[0]["front_left_suspension_joint_m_s"], "-0.3")
        self.assertEqual(rows[0]["rear_right_suspension_joint_m_s"], "0.2")
        self.assertEqual(rows[0]["joint_1_rad_s"], "22.0")
        self.assertNotIn("front_left_suspension_joint_rad", rows[0])

    def test_physics_is_exact_and_counts_between_frame_contacts(self):
        self.frame(0., 0., 0.)
        self.frame(.01, .005, 1.)
        metadata(self.db, physics_layout="time,collision_steps,collision_peak_n,period_max_ms,front_left_slip_mps")
        for t, count, peak in [(.01, 0., 0.), (.02, 2., 51.)]:
            blob = struct.pack("<5d", t, count, peak, 1.5, 0.4)
            self.db.execute("INSERT INTO physics VALUES(NULL,?,?,?)", (t, 2*t, blob))
        stats, rows = self.read()
        self.assertEqual(stats["collision_steps"], 2)
        self.assertEqual(stats["collision_peak_n"], 51.)
        self.assertEqual(stats["peak_slip_wheel"], "front_left")
        self.assertEqual(stats["peak_accel_mps2"], 100.)
        self.assertEqual(rows[0]["period_max_ms"], "")
        self.assertEqual(rows[1]["period_max_ms"], "1.5")

    def test_single_frame_and_missing_command(self):
        self.frame(0., 0.)
        stats, _ = self.read()
        self.assertIsNone(stats["realtime_factor"])
        self.assertNotIn("velocity_rmse_mps", stats)

    def test_flat_trial_excludes_contacts_after_disarm(self):
        metadata(self.db, world="flat", physics_layout="time,collision_steps,collision_peak_n,period_max_ms")
        for t, y, count in [(0., .8, 2), (.01, -.9, 3), (.02, -1., 0), (.03, -1., 7)]:
            self.frame(t, y)
            blob = struct.pack("<4d", t, count, count * 10, 1.)
            self.db.execute("INSERT INTO physics VALUES(NULL,?,?,?)", (t, 2*t, blob))
        self.db.execute("INSERT INTO keyboard(t,wall,keys) VALUES (0.,0.,'D'),(.02,.04,''),(.03,.06,'X')")
        stats, _ = self.read(ridge=True)
        self.assertEqual(stats["collision_steps"], 12)
        self.assertIn("已完成平地对照", stats["ridge"])
        self.assertIn("非支撑接触步数 3", stats["ridge"])
        self.assertNotIn("方向偏差", stats["ridge"])
        self.assertNotIn("控制频率", format_summary(stats))

    def test_ridge_direction_uses_body_velocity_and_measured_steering_modulo_pi(self):
        metadata(self.db, layout=LABEL + "|rear_right_steer2dummy_joint:3:10:9"
                 "|front_left_steer2dummy_joint:3:9:8")
        self.db.execute("INSERT INTO keyboard(t,wall,keys) VALUES (5.,10.,'D'),(8.1,16.2,'')")
        # Yaw pi. In the analysis window body (vx, vy) averages (+0.1, -1.0).
        for t, vx, fl, rr in [(5., -1., 0, 0), (6., 0., -86, 88),
                              (7., .2, 96, -94), (7.8, -1., 0, 0)]:
            blob = struct.pack("<22d", t, 0., 0., 0., 0., 0., 0., 1., 11., 12.,
                               math.radians(fl), math.radians(rr), -vx, 1., 0., 0., 0., 0., 0., 0., 0., 0.)
            self.db.execute("INSERT INTO frames VALUES(NULL,?,?,?)", (t, 2*t, blob))
        stats, _ = self.read(ridge=True)
        line = stats["ridge"]
        self.assertIn("车体系 vx +0.1000 m/s", line)
        self.assertIn("方向偏差 +5.71°", line)
        self.assertIn("front_left +5.00°，rear_right -3.00°", line)
        self.assertNotIn("rear_left", line)

    def test_control_settings_and_125_hz_snapshot_spacing(self):
        metadata(self.db, control_rate_hz=125, mhe=False, steer_load_nm=[.017, -.017, 0., .003],
                 physics_layout="time,collision_steps,collision_peak_n,period_max_ms,front_left_steer_load_nm")
        for t in [0., .016, .040, .072, .184]:
            self.frame(t, 0.)
            blob = struct.pack("<5d", t, 0., 0., 8., .017)
            self.db.execute("INSERT INTO physics VALUES(NULL,?,?,?)", (t, 2*t, blob))
        stats, rows = self.read()
        text = format_summary(stats)
        self.assertIn("控制频率 125 Hz，MHE 关闭", text)
        self.assertIn("+0.017、-0.017、+0、+0.003 N·m", text)
        self.assertIn("超过 24 ms 的帧间隔 2 处", text)
        self.assertEqual(stats["breaks"], 1)
        self.assertEqual(rows[0]["front_left_steer_load_nm"], "0.017")

    def test_peak_object_and_normal_belong_to_the_same_substep(self):
        metadata(self.db, geom_names=["ground_south", "front_left_wheel_collision"],
                 physics_layout="time,collision_steps,collision_peak_n,period_max_ms,ccd_tolerance,"
                 "collision_peak_time,collision_geom_a,collision_geom_b,collision_normal_x,"
                 "collision_normal_y,collision_normal_z,downward_wheel_contacts")
        for t, peak, substep, a, b, nz, count in [
                (.01, 0., 0., -1, -1, 0., 0), (.02, 465., .013, 0, 1, -1., 2),
                (.03, 90., .026, 8, 1, 0., 0)]:
            self.frame(t, 0.)
            blob = struct.pack("<12d", t, count, peak, 1.1, 1e-8, substep, a, b,
                               0., float(peak == 90.), nz, count)
            self.db.execute("INSERT INTO physics VALUES(NULL,?,?,?)", (t, 2*t, blob))
        stats, rows = self.read()
        self.assertEqual(stats["downward_wheel_contacts"], 2)
        self.assertEqual(stats["peak_contact"]["time"], .013)
        self.assertEqual(stats["peak_contact"]["normal"], [0., 0., -1.])
        self.assertIn("ground_south → front_left_wheel_collision", format_summary(stats))
        self.assertEqual([r["collision_name_a"] for r in rows], ["", "ground_south", "geom#8"])

    def test_bad_layout_or_empty_recording(self):
        with self.assertRaises(ValueError):
            layout(LABEL.replace("8:7", "7:7"))
        with self.assertRaisesRegex(ValueError, "不支持"):
            layout(LABEL.replace("joint_1:3", "joint_1:2"))
        with self.assertRaisesRegex(ValueError, "不支持"):
            layout(LABEL + "|front_left_suspension_joint:3:9:8")
        with self.assertRaisesRegex(ValueError, "没有快照"):
            self.read()


if __name__ == "__main__":
    unittest.main()
