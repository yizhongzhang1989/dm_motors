import unittest

import numpy as np

from following_trajectory_v9 import POSITION_BIN as B, evaluate
import following_trajectory_v8 as legacy_v8


def path_arguments(times, positions, origins, direction, stroke):
    """Build frozen bins from every original knot, without fitting origins."""
    count = round((times[-1]-times[0])/.1)
    bins = []
    for i in range(count):
        lo, hi = times[0]+i*.1, times[0]+(i+1)*.1
        delta = {a:float(np.interp(hi, p[:, 0], p[:, 1])-
                        np.interp(lo, p[:, 0], p[:, 1]))
                 for a, p in positions.items()}
        bins.append(dict(begin=lo, end=hi, A_delta=delta['A'], B_delta=delta['B']))
    return dict(bins=bins, positions=positions, origins=origins,
                reference_verified=True, begin=times[0], end=times[-1],
                direction=direction, free_verified=True,
                requested_stroke_rad=stroke, requested_speed=stroke/(times[-1]-times[0]))


class IndependentResolutionTest(unittest.TestCase):
    def test_independent_quantized_monotone_catchup_both_directions(self):
        times = np.array(sorted(set([i*.1 for i in range(26)]+
                                    list(np.arange(.0007, 2.5, .002)))))
        boundaries = {'A':[0, 15.5, 15.5, 31.5, 31.5, 47.5, 47.5]+[47.5]*19,
                      'B':[0, 11.375, 15.375, 27.375, 31.375, 43.375, 47.375]+[47.375]*19}
        for direction in [-1, 1]:
            with self.subTest(direction=direction):
                origins = {'A':direction*.75*B, 'B':direction*.25*B}
                true = {a:np.column_stack([times, origins[a]+direction*B*
                        np.interp(times, np.arange(26)*.1, q)])
                        for a, q in boundaries.items()}
                observed = {a:np.column_stack([times, np.floor(x[:, 1]/B+.5)*B])
                            for a, x in true.items()}
                for a in 'AB':
                    self.assertLess(float(np.max(abs(true[a][:, 1]-observed[a][:, 1]))), .5*B)
                    self.assertTrue(np.all(direction*np.diff(true[a][:, 1]) >= -1e-12))
                gap = direction*((true['A'][:, 1]-origins['A'])-
                                 (true['B'][:, 1]-origins['B']))
                self.assertGreaterEqual(float(gap.min()), -1e-12)
                actual = path_arguments(times, true, origins, direction, 47.5*B)
                measured = path_arguments(times, observed,
                    {a:float(p[0, 1]) for a, p in observed.items()}, direction, 47.5*B)
                old = legacy_v8.evaluate(**measured)
                new = evaluate(**measured)
                self.assertEqual(legacy_v8.evaluate(**actual)['response_supported_bins'], 25)
                self.assertEqual(evaluate(**actual)['response_supported_bins'], 25)
                self.assertEqual(old['response_supported_bins'], 22)
                self.assertEqual(new['response_supported_bins'], 25)
                self.assertEqual(new['legacy_v7'], old['legacy_v7'])
                self.assertEqual([x['index'] for x in new['details']
                                  if x['position_error_recovery_supported']], [1, 3, 5])
                self.assertTrue(new['free_leg_qualified'])

    @staticmethod
    def catchup(*, direction=1, crossing=0., a_end=12., b_end=None, interior=None):
        times = np.arange(101)*.002
        a = np.interp(times, [0., .1, .2], [0., 12., a_end])
        b = np.interp(times, [0., .1, .2], [0., 6., 12.+crossing if b_end is None else b_end])
        for t, q in interior or []:
            b[np.argmin(abs(times-t))] = q
        paths = {axis:np.column_stack([times, direction*B*x])
                 for axis, x in [('A', a), ('B', b)]}
        return path_arguments(times, paths, {'A':0., 'B':0.}, direction, abs(a_end)*B)

    def test_crossing_boundary_inside_exact_and_outside_both_directions(self):
        for direction in [-1, 1]:
            for crossing, okay in [(1.75, True), (2., True), (2.25, False)]:
                with self.subTest(direction=direction, crossing=crossing):
                    result = evaluate(**self.catchup(direction=direction, crossing=crossing))
                    detail = result['details'][1]
                    self.assertFalse(detail['v7_response_supported'])
                    self.assertEqual(detail['recovery_checks']['no_resolved_leader_crossing'], okay)
                    self.assertTrue(all(v for k, v in detail['recovery_checks'].items()
                                        if k != 'no_resolved_leader_crossing'))
                    self.assertEqual(detail['position_error_recovery_supported'], okay)
                    self.assertEqual(result['free_leg_qualified'], okay)

    def test_recovery_checks_still_reject_independent_faults(self):
        cases = [
            ('no_resolved_leader_crossing', dict(interior=[(.15, 15.)])),
            ('no_resolved_error_regrowth', dict(interior=[(.13, 11.), (.16, 8.)])),
            ('no_resolved_departure', dict(interior=[(.12, 3.)])),
            ('no_resolved_backward_B', dict(a_end=5., b_end=3.)),
            ('follower_makes_resolved_progress', dict(a_end=11., b_end=7.5)),
            ('resolved_error_reduction', dict(a_end=14., b_end=9.)),
        ]
        for direction in [-1, 1]:
            for check, values in cases:
                with self.subTest(direction=direction, check=check):
                    result = evaluate(**self.catchup(direction=direction, **values))
                    detail = result['details'][1]
                    self.assertFalse(detail['recovery_checks'][check])
                    self.assertFalse(detail['position_error_recovery_supported'])
                    # The retained v7 branch can still accept small delta error.
                    if not detail['v7_response_supported']:
                        self.assertFalse(detail['response_supported'])


class FollowingResolutionRecoveryTest(unittest.TestCase):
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

    def test_unresolved_crossing_can_be_bounded_observed_recovery(self):
        result = evaluate(**self.example(follower_end=10.))
        self.assertTrue(result['details'][1]['recovery_checks']['no_resolved_leader_crossing'])
        self.assertTrue(result['free_leg_qualified'])

    def test_hidden_raw_overshoot_is_not_removed_by_matching_endpoints(self):
        args = self.example()
        x = args['positions']['B'];index = np.argmin(abs(x[:, 0]-.15))
        x[index, 1] = -329.+11*B
        result = evaluate(**args)
        self.assertFalse(result['details'][1]['recovery_checks']['no_resolved_leader_crossing'])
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
