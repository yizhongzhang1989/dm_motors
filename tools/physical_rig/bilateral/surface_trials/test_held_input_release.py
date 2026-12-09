import unittest

import numpy as np

from held_input_release import assess
from usability_release_v6 import assess as previous


class HeldInputReleaseTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(626) / 125.
        self.q = {'A': .004 * np.minimum(self.t / .25, 1.),
                  'B': .002 * np.minimum(self.t / .25, 1.)}
        self.evidence = dict(evidence_verified=True, input_removed=True,
                             bilateral_active=True, master_unclamped=True,
                             held_contact_verified=True,
                             loaded_until_removal_verified=True)

    def test_loaded_release_can_recover_without_preceding_motion(self):
        for observation in ('native', 'output81'):
            result = assess(self.t, self.q, observation=observation, **self.evidence)
            self.assertEqual(result['status'], 'passed')
            self.assertEqual(result['release_kind'], 'held_contact')
            self.assertFalse(result['complete_contact_following_cycle_qualified'])

    def test_quiet_recovery_alone_cannot_prove_loaded_release(self):
        quiet = {axis: np.zeros_like(self.t) for axis in ('A', 'B')}
        for flag in self.evidence:
            for observation in ('native', 'output81'):
                result = assess(self.t, quiet, observation=observation,
                                **dict(self.evidence, **{flag: False}))
                self.assertEqual(result['status'], 'ineligible', (flag, observation))

    def test_contact_evidence_cannot_be_coerced_from_truthy_values(self):
        for flag in ('held_contact_verified', 'loaded_until_removal_verified'):
            for value in (1, 'true', None):
                with self.assertRaises(ValueError):
                    assess(self.t, self.q, **dict(self.evidence, **{flag: value}))

    def test_all_v6_numeric_results_and_extrema_are_retained(self):
        for observation in ('native', 'output81'):
            old = previous(self.t, self.q, observation=observation,
                           evidence_verified=True, input_removed=True,
                           bilateral_active=True, master_unclamped=True,
                           release_kind='held_contact', motion_verified=False)
            result = assess(self.t, self.q, observation=observation, **self.evidence)
            self.assertEqual(result['recovery'], old['recovery'])

    def test_late_motion_fails_even_with_all_evidence(self):
        q = {axis: values.copy() for axis, values in self.q.items()}
        q['A'][self.t >= 2.] += .01
        for observation in ('native', 'output81'):
            result = assess(self.t, q, observation=observation, **self.evidence)
            self.assertEqual(result['status'], 'failed')

    def test_incomplete_or_gapped_observation_is_rejected(self):
        for selection in (slice(None, -1), slice(1, None), slice(None, None, 4)):
            with self.assertRaises(ValueError):
                assess(self.t[selection],
                       {axis: values[selection] for axis, values in self.q.items()},
                       **self.evidence)


if __name__ == '__main__':
    unittest.main()
