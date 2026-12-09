import unittest

import numpy as np

from following_trajectory_v8 import POSITION_BIN as B, evaluate


class FollowingRecoveryTest(unittest.TestCase):
    @staticmethod
    def example(*, direction=1, follower_mid=4., follower_end=8., origin=0.):
        t = np.arange(-1, 102)*.002
        a = np.interp(t, [0., .1, .2], [0., 8*B, 8*B])*direction
        b = np.interp(t, [0., .1, .2], [0., follower_mid*B, follower_end*B])*direction
        # Distinct fixed physical offsets demonstrate origin invariance.
        series = {'A':np.column_stack([t+origin, a+6.]),
                  'B':np.column_stack([t+origin, b-329.])}
        bins = [dict(begin=origin+i*.1, end=origin+(i+1)*.1,
                     A_delta=direction*(8*B if i == 0 else 0.),
                     B_delta=direction*(follower_mid if i == 0 else
                                        follower_end-follower_mid)*B)
                for i in range(2)]
        return dict(bins=bins, positions=series, origins={'A':6., 'B':-329.},
                    reference_verified=True, begin=origin, end=origin+.2,
                    direction=direction, free_verified=True,
                    requested_stroke_rad=8*B, requested_speed=8*B/.2)

    def test_causal_follower_can_finish_catching_up_during_pause(self):
        for direction in [-1, 1]:
            result = evaluate(**self.example(direction=direction))
            self.assertFalse(result['legacy_v7']['free_leg_qualified'])
            self.assertTrue(result['free_leg_qualified'])
            self.assertEqual(result['recovery_only_bins'], 1)
            self.assertFalse(result['lightness_qualified'])
            self.assertFalse(result['hardware_admission'])

    def test_already_supported_trajectory_keeps_original_result(self):
        result = evaluate(**self.example(follower_mid=8., follower_end=8.))
        self.assertTrue(result['legacy_v7']['free_leg_qualified'])
        self.assertTrue(result['free_leg_qualified'])
        self.assertEqual(result['recovery_only_bins'], 0)

    def test_running_further_ahead_is_not_recovery(self):
        result = evaluate(**self.example(follower_mid=12., follower_end=16.))
        self.assertFalse(result['details'][1]['position_error_recovery_supported'])
        self.assertFalse(result['free_leg_qualified'])

    def test_leader_catching_a_stationary_follower_is_not_follower_recovery(self):
        args = self.example(follower_mid=12., follower_end=12.)
        x = args['positions']['A']
        x[:, 1] = 6.+np.interp(x[:, 0], [0., .1, .2], [0., 8*B, 12*B])
        args['bins'][1]['A_delta'] = 4*B
        args['requested_stroke_rad'] = 12*B
        result = evaluate(**args)
        checks = result['details'][1]['recovery_checks']
        self.assertFalse(checks['follower_initially_behind'])
        self.assertFalse(checks['follower_makes_resolved_progress'])
        self.assertFalse(result['free_leg_qualified'])

    def test_leader_backtracking_toward_stationary_follower_is_not_recovery(self):
        args = self.example(follower_mid=4., follower_end=4.)
        x = args['positions']['A']
        x[:, 1] = 6.+np.interp(x[:, 0], [0., .1, .2], [0., 8*B, 5*B])
        args['bins'][1]['A_delta'] = -3*B
        args['requested_stroke_rad'] = 5*B
        result = evaluate(**args)
        self.assertFalse(result['details'][1]['recovery_checks']['follower_makes_resolved_progress'])
        self.assertFalse(result['free_leg_qualified'])

    def test_crossing_leader_is_not_recovery_even_with_smaller_final_error(self):
        result = evaluate(**self.example(follower_end=10.))
        self.assertFalse(result['details'][1]['recovery_checks']['no_observed_leader_crossing'])
        self.assertFalse(result['free_leg_qualified'])

    def test_hidden_raw_overshoot_is_not_removed_by_matching_endpoints(self):
        args = self.example()
        x = args['positions']['B'];index = np.argmin(abs(x[:, 0]-.15))
        x[index, 1] = -329.+10*B
        result = evaluate(**args)
        self.assertFalse(result['details'][1]['recovery_checks']['no_observed_leader_crossing'])
        self.assertFalse(result['free_leg_qualified'])

    def test_repeated_error_growth_is_not_endpoint_only_recovery(self):
        args = self.example()
        x = args['positions']['B']
        x[np.argmin(abs(x[:, 0]-.13)), 1] = -329.+7*B
        x[np.argmin(abs(x[:, 0]-.16)), 1] = -329.+4*B
        result = evaluate(**args)
        self.assertFalse(result['details'][1]['recovery_checks']['no_resolved_error_regrowth'])
        self.assertFalse(result['free_leg_qualified'])

    def test_missing_right_left_and_internal_samples_fail_coverage(self):
        for fault in ['right', 'left', 'gap']:
            args = self.example();x = args['positions']['B']
            if fault == 'right': x = x[x[:, 0] < .2]
            elif fault == 'left': x = x[x[:, 0] > 0.]
            else: x = x[(x[:, 0] < .12) | (x[:, 0] > .16)]
            args['positions']['B'] = x
            result = evaluate(**args)
            self.assertFalse(result['raw_window_coverage'])
            self.assertFalse(result['free_leg_qualified'])

    def test_reference_and_free_evidence_are_required(self):
        for key in ['reference_verified', 'free_verified']:
            for value in [False, 1, 'true']:
                args = self.example();args[key] = value
                self.assertFalse(evaluate(**args)['free_leg_qualified'])

    def test_static_data_cannot_pass_declared_motion(self):
        args = self.example()
        for a, origin in args['origins'].items(): args['positions'][a][:, 1] = origin
        for row in args['bins']: row.update(A_delta=0., B_delta=0.)
        result = evaluate(**args)
        self.assertFalse(result['declared_motion_completed'])
        self.assertFalse(result['free_leg_qualified'])

    def test_bin_deltas_must_match_raw_path(self):
        args = self.example();args['bins'][1]['B_delta'] = 0.
        with self.assertRaises(ValueError): evaluate(**args)

    def test_original_all_bin_denominator_is_retained(self):
        args = self.example();args['bins'][0]['completed'] = False
        result = evaluate(**args)
        self.assertEqual(result['total_bins'], 2)
        self.assertFalse(result['free_leg_qualified'])
        args = self.example();args['bins'].pop()
        with self.assertRaises(ValueError): evaluate(**args)

    def test_real_clock_and_fixed_coordinate_offsets(self):
        result = evaluate(**self.example(origin=4260000.))
        self.assertTrue(result['free_leg_qualified'])

    def test_malformed_and_nonfinite_observations_rejected(self):
        for fault in ['nan', 'duplicate', 'shape']:
            args = self.example();x = args['positions']['B']
            if fault == 'nan': x[5, 1] = float('nan')
            elif fault == 'duplicate': x[5, 0] = x[4, 0]
            else: args['positions']['B'] = x[:, 0]
            with self.assertRaises(ValueError): evaluate(**args)


if __name__ == '__main__':
    unittest.main()
