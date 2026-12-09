import unittest

import numpy as np

from native_release_alignment import align, QUANTUM
from held_input_release import assess


class NativeAlignmentTests(unittest.TestCase):
    def streams(self, period=.002, stagger=.0008):
        t = np.arange(-2, int(5 / period) + 3) * period
        return {axis: np.column_stack((t + shift, np.full(len(t), 32000 * QUANTUM - 12.5)))
                for axis, shift in [('A', 0.), ('B', stagger)]}

    def score(self, data):
        t, q, audit = align(data, 0., 5.)
        result = assess(t, q, evidence_verified=True, input_removed=True,
                        bilateral_active=True, master_unclamped=True,
                        held_contact_verified=True, loaded_until_removal_verified=True)
        return result, audit

    def test_constant_staggered_streams_pass_with_complete_events(self):
        data = self.streams()
        result, audit = self.score(data)
        self.assertEqual(result['status'], 'passed')
        self.assertLess(audit['maximum_pair_skew_s'], .002)
        self.assertFalse(audit['historical_qualification_credit'])
        for axis in data:
            self.assertEqual(audit['axes'][axis]['original_window_events'],
                             np.sum((data[axis][:, 0] >= 0) & (data[axis][:, 0] <= 5)))

    def test_future_code_does_not_change_earlier_value(self):
        data = self.streams()
        data['A'][data['A'][:, 0] >= .1, 1] += QUANTUM
        t, q, _ = align(data, 0., 5.)
        self.assertTrue(np.all(q['A'][t < .1] == 0))
        self.assertTrue(np.all(q['A'][t >= .1] == QUANTUM))

    def test_last_bracket_is_required_but_its_value_is_not_used(self):
        data = self.streams()
        first = align(data, 0., 5.)
        data['B'][data['B'][:, 0] > 5., 1] += 10 * QUANTUM
        second = align(data, 0., 5.)
        np.testing.assert_array_equal(first[1]['B'], second[1]['B'])

    def test_single_event_three_code_overshoot_is_not_smoothed(self):
        for sign in (-1, 1):
            data = self.streams()
            data['A'][50, 1] += sign * 3 * QUANTUM
            result, _ = self.score(data)
            self.assertEqual(result['status'], 'failed')
            self.assertFalse(result['recovery']['A']['checks']['recovery_interval_excursion'])

    def test_staggered_equal_code_step_keeps_intermediate_relative_event(self):
        data = self.streams()
        for axis in data:
            data[axis][data[axis][:, 0] >= .1, 1] += 3 * QUANTUM
        t, q, _ = align(data, 0., 5.)
        self.assertEqual(max(q['A'] - q['B']), 3 * QUANTUM)
        result, _ = self.score(data)
        self.assertFalse(result['recovery']['relative']['checks']['recovery_interval_excursion'])

    def test_drift_and_late_motion_remain_failures(self):
        data = self.streams()
        data['A'][:, 1] += np.clip(np.floor((data['A'][:, 0] - 4.) * 10), 0, 10) * QUANTUM
        result, _ = self.score(data)
        self.assertEqual(result['status'], 'failed')
        self.assertFalse(result['recovery']['A']['checks']['median_drift'])

    def test_unequal_cadence_retains_all_events(self):
        data = self.streams()
        data['B'] = data['B'][::2]
        result, audit = self.score(data)
        self.assertEqual(result['status'], 'passed')
        self.assertLess(audit['maximum_pair_skew_s'], .005)

    def test_gap_and_skew_are_rejected_without_discarding_samples(self):
        for stride in (4, 12):
            data = self.streams()
            data['B'] = data['B'][::stride]
            with self.assertRaises(ValueError):
                align(data, 0., 5.)

    def test_both_missing_endpoint_brackets_rejected(self):
        for side in ('left', 'right'):
            data = self.streams()
            data['A'] = data['A'][data['A'][:, 0] > 0] if side == 'left' else data['A'][data['A'][:, 0] < 5]
            with self.assertRaises(ValueError):
                align(data, 0., 5.)

    def test_fractional_native_value_duplicates_and_nonfinite_rejected(self):
        for defect in ('fraction', 'duplicate', 'nan', 'wrap'):
            data = self.streams()
            if defect == 'fraction': data['A'][50, 1] += QUANTUM / 1000
            if defect == 'duplicate': data['A'][50, 0] = data['A'][49, 0]
            if defect == 'nan': data['A'][50, 1] = np.nan
            if defect == 'wrap': data['A'][49:51, 1] = [65535 * QUANTUM - 12.5, -12.5]
            with self.assertRaises(ValueError):
                align(data, 0., 5.)


if __name__ == '__main__':
    unittest.main()
