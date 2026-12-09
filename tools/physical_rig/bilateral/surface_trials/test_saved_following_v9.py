import unittest

from saved_following_v9 import assess
import test_following_trajectory_v9 as recovery_tests


class SavedFollowingV9Test(unittest.TestCase):
    def example(self):
        x = recovery_tests.FollowingResolutionRecoveryTest.example(origin=4260000.)
        feedback = [dict(axis=i, receive_time=float(t), position=float(q),
                         feedback_count=k+1, absolute_position_valid=True)
                    for i, a in [(1, 'A'), (2, 'B')]
                    for k, (t, q) in enumerate(x['positions'][a])]
        states = [dict(controller_source='actual', phase=3, direction=1,
                       origin_a=6., origin_b=-329., host_time=4260000.+t)
                  for t in [-.01, .1, .21]]
        return dict(feedback=feedback, controller_states=states,
                    lifecycle_origins=[6., -329.], protocol_verified=True,
                    lifecycle_verified=True, expected_source='actual',
                    go=4260000., begin=0., end=.2, direction=1, free_verified=True,
                    requested_stroke_rad=x['requested_stroke_rad'],
                    requested_speed=x['requested_speed'])

    def test_exact_origins_and_all_original_samples(self):
        result = assess(**self.example())
        self.assertTrue(result['score']['free_leg_qualified'])
        self.assertFalse(result['score']['legacy_v7']['free_leg_qualified'])
        self.assertEqual(result['original_feedback_counts'], {'A':103, 'B':103})
        self.assertEqual(set(result['scores']), {'v7', 'v8', 'v9'})
        self.assertEqual(result['scores']['v7'], result['score']['legacy_v7'])
        self.assertEqual(result['scores']['v9'], result['score'])
        self.assertTrue(result['scores']['v8']['free_leg_qualified'])

    def test_unverified_or_wrong_source_evidence_rejected(self):
        for key, value in [('protocol_verified', False), ('lifecycle_verified', 1),
                           ('expected_source', 'other')]:
            args = self.example(); args[key] = value
            with self.assertRaises(ValueError): assess(**args)

    def test_changed_origin_or_direction_rejected(self):
        for key, value in [('origin_b', -328.99), ('direction', -1)]:
            args = self.example(); args['controller_states'][1][key] = value
            with self.assertRaises(ValueError): assess(**args)
        args = self.example(); args['lifecycle_origins'][0] += .001
        with self.assertRaises(ValueError): assess(**args)

    def test_missing_raw_interval_is_preserved_as_incomplete(self):
        args = self.example()
        args['feedback'] = [x for x in args['feedback'] if not
                            (x['axis'] == 2 and 4260000.12 < x['receive_time'] < 4260000.16)]
        result = assess(**args)
        self.assertEqual(result['score']['total_bins'], 2)
        self.assertFalse(result['score']['free_leg_qualified'])

    def test_invalid_or_reordered_raw_feedback_rejected(self):
        for key, value in [('absolute_position_valid', False),
                           ('feedback_count', 1), ('position', float('nan'))]:
            args = self.example(); args['feedback'][5][key] = value
            with self.assertRaises(ValueError): assess(**args)

    def test_controller_evidence_must_span_interval(self):
        args = self.example(); args['controller_states'].pop()
        with self.assertRaises(ValueError): assess(**args)

    def test_versions_preserve_different_crossing_results(self):
        args = self.example()
        path = recovery_tests.FollowingResolutionRecoveryTest.example(
            origin=4260000., follower_end=10.)['positions']['B']
        follower_rows = [r for r in args['feedback'] if r['axis'] == 2]
        for row, (_, q) in zip(follower_rows, path):
            row['position'] = float(q)
        result = assess(**args)
        self.assertFalse(result['scores']['v7']['free_leg_qualified'])
        self.assertFalse(result['scores']['v8']['free_leg_qualified'])
        self.assertTrue(result['scores']['v9']['free_leg_qualified'])

    def test_duplicate_reversed_or_nonfinite_controller_time_rejected(self):
        for value in [4260000.-.01, 4260000.-.02, float('nan')]:
            args = self.example(); args['controller_states'][1]['host_time'] = value
            with self.assertRaises(ValueError): assess(**args)

    def test_nonintegral_window_and_missing_axis_rejected(self):
        args = self.example(); args['end'] = .21
        with self.assertRaises(ValueError): assess(**args)
        args = self.example(); args['feedback'] = [r for r in args['feedback'] if r['axis'] == 1]
        with self.assertRaises(ValueError): assess(**args)


if __name__ == '__main__':
    unittest.main()
