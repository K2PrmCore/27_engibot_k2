"""纯数值测试，使用 python3 -m unittest discover -s tests。"""

import unittest

import numpy as np

from compare import compare
from engibot_analysis_base.analysis import align, timestamps
from engibot_analysis_base.metrics import rmse, segments, spectrum, stats


class AnalysisTest(unittest.TestCase):
    def test_no_future_or_stale_request(self):
        t = np.array([99, 100, 125, 131, 170]) * 1_000_000
        other = np.array([100, 165]) * 1_000_000
        result = align(t, other, np.array([1., 2.]), 0.03)
        np.testing.assert_allclose(result, [np.nan, 1, 1, np.nan, 2])

    def test_nan_is_not_zero(self):
        self.assertEqual(rmse([np.nan, -3, 3]), 3)
        self.assertEqual(stats([1, np.nan])["count"], 1)
        self.assertTrue(np.isnan(stats([np.nan])["std"]))

    def test_segment_boundaries(self):
        time = np.array([0., 0.01, 0.02, 0.03, 0.2, 0.21])
        parts = segments([True, True, False, True, True, True], time, 0.03)
        self.assertEqual(parts, [slice(0, 2), slice(3, 4), slice(4, 6)])
        with self.assertRaises(ValueError):
            timestamps([{"t_ns": 2}, {"t_ns": 1}])

    def test_spectrum(self):
        t = np.arange(500) / 125
        x = 3 * np.sin(2 * np.pi * 10 * t) + 1
        f, amplitude = spectrum(t, x)
        self.assertAlmostEqual(f[amplitude.argmax()], 10)
        self.assertAlmostEqual(amplitude.max(), 3, places=3)
        t[250:] += 0.1
        with self.assertRaises(ValueError):
            spectrum(t, x)

    def test_comparison(self):
        rows = list(compare({"a": ("0", "s")}, {"a": ("1", "s")}))
        self.assertEqual(rows[0][-1], "")
        with self.assertRaises(ValueError):
            list(compare({"a": ("1", "ms")}, {"a": ("1", "s")}))
