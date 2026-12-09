import unittest

import numpy as np

from usability_release_v5 import assess as previous
from usability_release_v6 import assess, SPEC


class OutputQuiescentTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(626) / 125.
        self.bin = SPEC['normal_release']['position_bin_rad']
        self.evidence = dict(evidence_verified=True, input_removed=True,
                             bilateral_active=True, master_unclamped=True,
                             release_kind='moving', motion_verified=True)

    def evaluate(self, a, b=None, **kw):
        return assess(self.t, {'A': a, 'B': np.zeros_like(a) if b is None else b},
                      observation='output81', **dict(self.evidence, **kw))

    def test_bounded_quiescent_variation_with_stable_medians(self):
        a = 1.2 * self.bin * np.sin(2 * np.pi * 25 * self.t)
        r = self.evaluate(a)
        self.assertEqual(r['legacy_v5']['status'], 'failed')
        self.assertEqual(r['status'], 'passed')
        self.assertEqual(r['recovery']['A']['metrics']['terminal_range_rad'],
                         r['legacy_v5']['recovery']['A']['metrics']['terminal_range_rad'])

    def test_range_boundary_and_extremum_are_not_filtered(self):
        a = np.zeros_like(self.t)
        for amplitude, expected in [(2., True), (2.01, False)]:
            x = a.copy()
            x[-5], x[-4] = -amplitude * self.bin, amplitude * self.bin
            r = self.evaluate(x)
            self.assertEqual(r['recovery']['A']['checks']['terminal_range'], expected)
            self.assertEqual(r['status'] == 'passed', expected)

    def test_slow_creep_cannot_hide_inside_relaxed_extreme_envelope(self):
        a = 2 * self.bin * np.clip((self.t - .5) / 4.5, 0, 1)
        r = self.evaluate(a)
        self.assertEqual(r['legacy_v5']['status'], 'passed')
        self.assertFalse(r['recovery']['A']['checks']['settled_median_range'])
        self.assertEqual(r['status'], 'failed')

    def test_median_boundary_and_returning_excursion(self):
        for amplitude, expected in [(1., True), (1.01, False)]:
            a = self.bin * amplitude * ((self.t >= 2.) & (self.t < 3.))
            r = self.evaluate(a)
            self.assertEqual(r['recovery']['A']['checks']['settled_median_range'], expected)
            self.assertEqual(r['status'] == 'passed', expected)

    def test_legitimate_early_recovery_and_late_motion(self):
        a = self.bin * 10 * np.minimum(self.t / .3, 1.)
        self.assertEqual(self.evaluate(a)['status'], 'passed')
        a[self.t >= 2.] += 4 * self.bin
        self.assertEqual(self.evaluate(a)['status'], 'failed')

    def test_native_B_relative_and_other_A_checks_unchanged(self):
        a = self.bin * np.sin(2 * np.pi * 3 * self.t)
        b = self.bin * .5 * np.cos(2 * np.pi * 2 * self.t)
        original = previous(self.t, {'A': a, 'B': b}, **self.evidence)
        current = assess(self.t, {'A': a, 'B': b}, **self.evidence)
        self.assertEqual(current['recovery'], original['recovery'])
        current = self.evaluate(a, b)
        for axis in ('B', 'relative'):
            self.assertEqual(current['recovery'][axis], current['legacy_v5']['recovery'][axis])
        for key in ('settling', 'dwell', 'median_drift', 'recovery_interval_excursion'):
            self.assertEqual(current['recovery']['A']['checks'][key],
                             current['legacy_v5']['recovery']['A']['checks'][key])

    def test_translation_sign_and_evidence(self):
        a = 1.2 * self.bin * np.sin(2 * np.pi * 25 * self.t)
        for offset in (0., 7., -333.):
            for sign in (-1, 1):
                r = self.evaluate(offset + sign * a, np.full_like(a, offset))
                self.assertEqual(r['status'], 'passed')
        self.assertEqual(self.evaluate(a, bilateral_active=False)['status'], 'ineligible')
        self.assertEqual(self.evaluate(a, motion_verified=False)['status'], 'ineligible')

    def test_gap_nonfinite_and_incomplete_window_rejected(self):
        a = np.zeros_like(self.t)
        for selection in (slice(None, None, 4), slice(1, None), slice(None, -1)):
            with self.assertRaises(ValueError):
                assess(self.t[selection], {'A': a[selection], 'B': a[selection]},
                       observation='output81', **self.evidence)
        a[300] = np.nan
        with self.assertRaises(ValueError):
            self.evaluate(a)


if __name__ == '__main__':
    unittest.main()
