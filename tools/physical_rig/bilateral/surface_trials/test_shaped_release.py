import unittest
import numpy as np
from shaped_release import assess, settling_deadline
from held_input_release import assess as legacy

BIN = 25/65535
FLAGS = dict(evidence_verified=True, input_removed=True, bilateral_active=True,
             master_unclamped=True, held_contact_verified=True,
             loaded_until_removal_verified=True)


class ShapedReleaseTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(6001) * .002

    def score(self, a=None, b=None, k=137.5, observation='output81', **flags):
        a = np.zeros_like(self.t) if a is None else a
        b = np.zeros_like(self.t) if b is None else b
        return assess(self.t, dict(A=a, B=b), stiffness=k, observation=observation,
                      **dict(FLAGS, **flags))

    def test_zero_and_large_coordinate_translation(self):
        r = self.score(np.full_like(self.t, 4.9), np.full_like(self.t, -329.))
        self.assertEqual(r['status'], 'passed')
        self.assertFalse(r['full_usability_qualified'])

    def test_slow_monotone_is_distinct_from_fast_quality(self):
        for k, tau in [(20., .5), (137.5, .5), (500., .5), (750., 1.), (1000., 1.5)]:
            with self.subTest(k=k):
                a = 20*BIN*np.exp(-self.t/tau)
                self.assertEqual(self.score(a, k=k)['status'], 'passed')
                old = self.t <= 5
                r = legacy(self.t[old], dict(A=a[old], B=np.zeros(np.sum(old))),
                           observation='output81', **FLAGS)
                self.assertEqual(r['status'], 'failed')

    def test_deadline_exact_and_one_sample_late(self):
        for k, deadline in [(20., 2.), (137.5, 2.), (750., 4.), (1000., 6.)]:
            self.assertEqual(settling_deadline(k), deadline)
            a = np.where(self.t < deadline, 3*BIN, 0.)
            self.assertEqual(self.score(a, k=k)['status'], 'passed')
            a = np.where(self.t < deadline+.002, 3*BIN, 0.)
            self.assertFalse(self.score(a, k=k)['recovery']['A']['checks']['settling'])

    def test_quiet_median_exact_and_above_boundary(self):
        for scale, passed in [(1., True), (1.01, False), (2., False)]:
            a = np.where((self.t >= 7) & (self.t < 7.5), scale*BIN, 0.)
            self.assertEqual(self.score(a)['recovery']['A']['checks']['settled_median_range'], passed)

    def test_quiet_blocks_are_fixed(self):
        r = self.score()['recovery']['A']['metrics']['settled_halfsecond_blocks']
        self.assertEqual([x['window'] for x in r], [[7+i*.5, 7.5+i*.5] for i in range(10)])

    def test_drift_undamped_and_growing_oscillation_fail(self):
        for a in [BIN*self.t, 4*BIN*np.sin(2*np.pi*self.t),
                  .5*BIN*np.exp(self.t/5)*np.sin(2*np.pi*self.t)]:
            self.assertEqual(self.score(a)['status'], 'failed')

    def test_transient_outside_recovery_interval_not_hidden(self):
        a = np.where(self.t < .1, 0., np.where(self.t < .2, -3*BIN, 0.))
        self.assertFalse(self.score(a)['recovery']['A']['checks']['recovery_interval_excursion'])

    def test_tail_spike_not_removed_by_medians(self):
        a = np.zeros_like(self.t);a[-50] = 5*BIN
        self.assertEqual(self.score(a)['status'], 'failed')

    def test_native_and_B_relative_still_mandatory(self):
        for observation in ['native', 'output81']:
            r = self.score(b=.005*self.t, observation=observation)
            self.assertEqual(r['status'], 'failed')
            self.assertFalse(r['recovery']['B']['passed'])
            self.assertFalse(r['recovery']['relative']['passed'])

    def test_missing_evidence_is_ineligible(self):
        for flag in FLAGS:
            self.assertEqual(self.score(**{flag: False})['status'], 'ineligible')
        with self.assertRaises(ValueError):self.score(bilateral_active=1)

    def test_incomplete_duplicate_gap_nonfinite_channels_rejected(self):
        cases = [self.t[:2501], self.t[:-1], np.r_[self.t[:50], self.t[49:]],
                 np.r_[self.t[:50], self.t[62:]], np.r_[np.nan, self.t[1:]]]
        for t in cases:
            with self.assertRaises(ValueError):
                assess(t, dict(A=np.zeros_like(t), B=np.zeros_like(t)), stiffness=137.5, **FLAGS)
        with self.assertRaises(ValueError):assess(self.t, dict(A=np.zeros_like(self.t)), stiffness=137.5, **FLAGS)
        a = np.zeros_like(self.t);a[25] = np.inf
        with self.assertRaises(ValueError):self.score(a)

    def test_gain_domain_and_continuous_deadline(self):
        for k in [True, 19.99, 1000.01, float('nan'), float('inf')]:
            with self.assertRaises(ValueError):settling_deadline(k)
        self.assertAlmostEqual(settling_deadline(500.01), 2.00008)


if __name__ == '__main__':unittest.main()
