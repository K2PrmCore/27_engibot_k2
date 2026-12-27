"""用短日志核对时间、量纲及有效性，不依赖历史文件路径。"""

import tempfile
import unittest
from pathlib import Path

from swerve.analyze_mhe import MheAnalysis
from swerve.analyze_mpc import MpcAnalysis


class DiagnosticsTest(unittest.TestCase):
    def parse(self, analysis, text):
        analysis.notes = []
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "example.log"
            path.write_text(text)
            return analysis.parse_log(path)

    def test_mpc(self):
        rows = self.parse(MpcAnalysis(), """[100.25] DIAG solver: wait=0.4ms solve=6.0ms
[101.000000001] DIAG update_mpc valid=0 gen_ok=0 age=12034
""")
        self.assertEqual(rows[0]["t_ns"], 100250000000)
        self.assertEqual(rows[0]["solve_us"], 6000)
        self.assertEqual(rows[1]["t_ns"], 101000000001)
        self.assertNotIn("age_s", rows[1])

    def test_mhe(self):
        rows = self.parse(MheAnalysis(), "[103.5] 车辆 MHE enabled=1 valid=1 applied=0")
        self.assertEqual(rows[0]["applied"], 0)
        self.assertEqual(rows[0]["valid"], 1)
        rows = self.parse(MheAnalysis(), "seq=2 t=0.016 valid=1 samples=8 solve_us=34300")
        self.assertEqual(rows[0]["t_ns"], 16000000)
        self.assertEqual(rows[0]["solve_us"], 34300)
        self.assertNotIn("applied", rows[0])
