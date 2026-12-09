import unittest

import numpy as np

from unloaded_motion_metrics import analyze
from unloaded_slow_stroke import INDICES, OFFSETS, POSITION_BIN


class MotionMetricsTests(unittest.TestCase):
    def samples(self):
        t = np.arange(16001) / 500
        q = np.interp(t * 500, INDICES, OFFSETS) * POSITION_BIN
        return {a: np.array([t, q * (1 if a == 3 else -1),
                             np.full_like(t, .2), np.full_like(t, .21)])
                for a in (1, 2, 3)}

    def test_following_stroke_and_stationary_release(self):
        r = analyze(self.samples(), go=0., zero=26.)
        self.assertTrue(r['all_sustained_motion_passed'])
        self.assertTrue(r['all_recovery_passed'])
        self.assertFalse(r['lightness_qualified'])

    def test_stationary_slave_is_not_light_following(self):
        s = self.samples()
        s[2][1] = 0
        r = analyze(s, go=0., zero=26.)
        self.assertFalse(r['all_sustained_motion_passed'])
        self.assertTrue(all(not w['axes'][2]['passed'] for w in r['windows']))

    def test_common_drift_is_not_hidden_by_relative_settling(self):
        s = self.samples()
        for a in (1, 2):
            s[a][1] += .02 * np.maximum(0, s[a][0] - 26)
        r = analyze(s, go=0., zero=26.)
        self.assertTrue(r['recovery']['relative']['passed'])
        self.assertFalse(r['recovery']['1']['passed'])
        self.assertFalse(r['recovery']['2']['passed'])
        self.assertFalse(r['all_recovery_passed'])

    def test_oscillation_does_not_pass_terminal_recovery(self):
        s = self.samples()
        t = s[2][0]
        s[2][1] += np.where(t > 26, .004 * np.sin(2 * np.pi * 8 * (t - 26)), 0)
        r = analyze(s, go=0., zero=26.)
        self.assertFalse(r['all_recovery_passed'])

    def test_missing_coverage_and_feedback_gap_rejected(self):
        for cut in (slice(1, None), slice(None, 14000)):
            s = self.samples()
            s[1] = s[1][:, cut]
            with self.assertRaises(ValueError):
                analyze(s, go=0., zero=26.)
        s = self.samples()
        s[1] = np.delete(s[1], np.arange(100, 120), axis=1)
        with self.assertRaises(ValueError):
            analyze(s, go=0., zero=26.)


if __name__ == '__main__':
    unittest.main()
