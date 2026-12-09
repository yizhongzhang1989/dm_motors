import unittest
import json

import numpy as np

from usability_release import assess


class ReleaseAcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(2501) / 500
        self.proof = dict(evidence_verified=True, input_removed=True,
                          bilateral_active=True, master_unclamped=True,
                          motion_verified=True)

    def evaluate(self, a, b=None, **overrides):
        proof = dict(self.proof, **overrides)
        return assess(self.t, {'A': a, 'B': np.zeros_like(a) if b is None else b}, **proof)

    def test_elastic_recovery_is_not_ripple(self):
        a = .01 * (1 - np.exp(-self.t / .03))
        r = self.evaluate(a)
        self.assertGreater(r['recovery']['relative']['metrics']['full_range_rad'], .003)
        self.assertEqual(r['status'], 'passed')
        self.assertFalse(r['goal_complete'])
        json.dumps(r, allow_nan=False)

    def test_short_overshoot_still_fails(self):
        a = .004 * np.exp(-self.t / .1) * np.sin(30 * self.t)
        r = self.evaluate(a)
        self.assertEqual(r['status'], 'failed')
        self.assertFalse(r['recovery']['A']['checks']['overshoot'])

    def test_common_motion_is_not_hidden_by_relative_signal(self):
        a = .005 * np.sin(2 * np.pi * self.t)
        r = self.evaluate(a, a)
        self.assertTrue(r['recovery']['relative']['passed'])
        self.assertEqual(r['status'], 'failed')

    def test_drift_and_late_settling_fail(self):
        for a in (.004 * self.t, np.where(self.t < 4.8, .01, 0)):
            with self.subTest():
                self.assertEqual(self.evaluate(a)['status'], 'failed')

    def test_missing_protocol_evidence_never_passes(self):
        for key in self.proof:
            with self.subTest(key=key):
                self.assertEqual(self.evaluate(np.zeros_like(self.t), **{key: False})['status'], 'ineligible')

    def test_wall_hold_is_separate_from_moving_release(self):
        r = self.evaluate(np.zeros_like(self.t), release_kind='held_contact', motion_verified=False)
        self.assertEqual(r['status'], 'passed')
        self.assertEqual(r['release_kind'], 'held_contact')

    def test_missing_tail_or_sampling_gap_rejected(self):
        for t in (self.t[:-1], np.delete(self.t, np.arange(500, 520))):
            with self.assertRaises(ValueError):
                assess(t, {'A': np.zeros_like(t), 'B': np.zeros_like(t)}, **self.proof)

    def test_translation_and_mirroring(self):
        a = .006 * (1 - np.exp(-self.t / .03))
        self.assertEqual(self.evaluate(a)['status'], self.evaluate(300-a, np.full_like(a, -334))['status'])

    def test_exact_two_bin_boundary_is_translation_invariant(self):
        b = np.where((self.t >= .6) & (self.t < .61), 2*25/65535, 0.)
        for offset in (0, -334, 300):
            r = self.evaluate(np.zeros_like(b), b + offset)
            self.assertEqual(r['status'], 'passed')
            self.assertEqual(r['recovery']['relative']['metrics']['settling_time_with_terminal_dwell_s'], 0.)


if __name__ == '__main__':
    unittest.main()
