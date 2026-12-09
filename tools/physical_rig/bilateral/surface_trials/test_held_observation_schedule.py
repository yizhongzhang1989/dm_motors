import unittest

import numpy as np

from held_observation_schedule import (
    NATIVE_RANGE, assess_terminal_bridge, schedule,
)


class HeldObservationScheduleTest(unittest.TestCase):
    def test_complete_fixed_window_and_query_phase_reserve(self):
        result = schedule(source_end=26., constant_start=9.)
        self.assertEqual(result['window'], [22.98, 25.98])
        self.assertEqual(result['duration'], 3.)
        # Queries end with the source. All eight nominal 1 ms phase examples
        # still bracket the prospectively fixed window without a post-end read.
        for phase in np.arange(8)*.001:
            t = np.arange(9.+phase, 26., .008)
            left = np.searchsorted(t, result['window'][0], side='right')-1
            right = np.searchsorted(t, result['window'][1], side='left')
            self.assertGreaterEqual(left, 0)
            self.assertLess(right, len(t))
            self.assertLess(t[right], 26.)
        self.assertFalse(result['hardware_admission'])

    def test_no_shortened_or_nonfinite_window(self):
        for end, start in [(3., 0.), (26., 23.), (26., -1.), (float('nan'), 9.),
                           (float('inf'), 9.), (True, 0.), ('26', 9.), (1e20, 0.)]:
            with self.assertRaises(ValueError):
                schedule(source_end=end, constant_start=start)

    @staticmethod
    def samples(origin=100.):
        t = origin + np.arange(-12, 4)*.002
        return {a:np.column_stack([t, np.full(len(t), i)])
                for i, a in enumerate('ABC')}

    def test_full_raw_bridge_at_real_clock_scale(self):
        end = 4261501.6
        result = assess_terminal_bridge(self.samples(end), scheduled_end=end,
                                        first_zero=end+.001, held_command_verified=True)
        self.assertTrue(result['passed'])
        self.assertFalse(result['contact_proven'])
        self.assertFalse(result['hardware_admission'])
        self.assertFalse(result['output_precision_after_last_sample_proven'])

    def test_missing_right_left_and_internal_gap_rejected(self):
        for fault in ['right', 'left', 'gap']:
            rows = self.samples()
            if fault == 'right': rows['C'] = rows['C'][rows['C'][:, 0] < 100.001]
            if fault == 'left': rows['C'] = rows['C'][rows['C'][:, 0] > 99.98]
            if fault == 'gap': rows['C'] = rows['C'][[0, -1]]
            result = assess_terminal_bridge(rows, scheduled_end=100., first_zero=100.001,
                                            held_command_verified=True)
            self.assertFalse(result['passed'])
            self.assertFalse(result['checks']['C_coverage'])

    def test_original_extremum_and_range_limit_retained(self):
        rows = self.samples()
        rows['B'][7, 1] += NATIVE_RANGE
        self.assertTrue(assess_terminal_bridge(rows, scheduled_end=100., first_zero=100.001,
                                               held_command_verified=True)['passed'])
        rows['B'][7, 1] += 1e-8
        result = assess_terminal_bridge(rows, scheduled_end=100., first_zero=100.001,
                                        held_command_verified=True)
        self.assertFalse(result['checks']['B_stationary'])
        self.assertTrue(result['axes']['B']['all_bracketing_extrema_retained'])

    def test_early_late_zero_and_unverified_held_command_rejected(self):
        for zero, held in [(99.999, True), (100.00401, True), (100.001, False),
                           (100.001, 1)]:
            self.assertFalse(assess_terminal_bridge(self.samples(), scheduled_end=100.,
                                                    first_zero=zero,
                                                    held_command_verified=held)['passed'])

    def test_bad_samples_and_wrong_axes_rejected(self):
        for fault in ['nan', 'duplicate', 'shape', 'empty']:
            rows = self.samples()
            if fault == 'nan': rows['A'][4, 1] = float('nan')
            if fault == 'duplicate': rows['A'][4, 0] = rows['A'][3, 0]
            if fault == 'shape': rows['A'] = rows['A'][:, 0]
            if fault == 'empty': rows['A'] = []
            self.assertFalse(assess_terminal_bridge(rows, scheduled_end=100., first_zero=100.001,
                                                    held_command_verified=True)['passed'])
        with self.assertRaises(ValueError):
            assess_terminal_bridge({}, scheduled_end=100., first_zero=100.001,
                                   held_command_verified=True)


if __name__ == '__main__':
    unittest.main()
