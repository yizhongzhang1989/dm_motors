import unittest

import numpy as np

from usability_release_v5 import assess, SPEC


class RecoveryIntervalTests(unittest.TestCase):
    def setUp(self):
        self.t = np.linspace(0., 5., 2501)
        self.bin = SPEC['normal_release']['position_bin_rad']
        self.evidence = dict(evidence_verified=True, input_removed=True,
                             bilateral_active=True, master_unclamped=True,
                             release_kind='moving', motion_verified=True)

    def evaluate(self, knots, offset=0., sign=1.):
        times, values = zip(*knots)
        a = offset + sign * self.bin * np.interp(self.t, times, values)
        return assess(self.t, {'A': a, 'B': np.full_like(a, offset)},
                      **self.evidence)

    def test_direction_boundary_has_no_scoring_discontinuity(self):
        for final in (-1.99, -2.01):
            for sign in (-1., 1.):
                r = self.evaluate([(0., 0.), (.05, 1.), (.3, final), (5., final)],
                                  sign=sign)
                self.assertEqual(r['status'], 'passed')
                self.assertAlmostEqual(r['recovery']['A']['metrics'][
                    'maximum_excursion_outside_recovery_interval_rad'], self.bin)

    def test_resolved_initial_reversal_is_not_hidden(self):
        r = self.evaluate([(0., 0.), (.04, -5.), (.3, 10.), (5., 10.)])
        self.assertTrue(r['legacy_original']['recovery']['A']['checks']['overshoot'])
        self.assertFalse(r['recovery']['A']['checks']['recovery_interval_excursion'])
        self.assertEqual(r['status'], 'failed')

    def test_out_and_back_excursion_and_oscillation_fail(self):
        for knots in [[(0., 0.), (.05, 4.), (.3, 0.), (5., 0.)],
                      [(0., 0.), (.04, 4.), (.08, -4.), (.3, 0.), (5., 0.)]]:
            self.assertEqual(self.evaluate(knots)['status'], 'failed')

    def test_late_settling_and_terminal_drift_still_fail(self):
        for knots in [[(0., 0.), (1., 10.), (5., 10.)],
                      [(0., 0.), (.3, 10.), (4., 10.), (5., 15.)]]:
            self.assertEqual(self.evaluate(knots)['status'], 'failed')

    def test_translation_and_other_checks_are_preserved(self):
        knots = [(0., 0.), (.05, 1.), (.3, -1.99), (5., -1.99)]
        for offset in (0., -333., 7.):
            r = self.evaluate(knots, offset=offset)
            self.assertEqual(r['status'], 'passed')
            for axis, row in r['recovery'].items():
                old = r['legacy_original']['recovery'][axis]
                for key in ('settling', 'dwell', 'terminal_range', 'median_drift'):
                    self.assertEqual(row['checks'][key], old['checks'][key])
                self.assertEqual(row['overshoot_limit_rad'], old['overshoot_limit_rad'])

    def test_evidence_coverage_and_nonfinite_validation_remain_required(self):
        q = np.zeros_like(self.t)
        self.assertEqual(assess(self.t, {'A': q, 'B': q})['status'], 'ineligible')
        with self.assertRaises(ValueError):
            assess(self.t[::20], {'A': q[::20], 'B': q[::20]}, **self.evidence)
        q[100] = np.nan
        with self.assertRaises(ValueError):
            assess(self.t, {'A': q, 'B': np.zeros_like(q)}, **self.evidence)


if __name__ == '__main__':
    unittest.main()
