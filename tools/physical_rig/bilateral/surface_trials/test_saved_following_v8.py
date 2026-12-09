import unittest

from saved_following_v8 import assess
from test_following_trajectory_v8 import FollowingRecoveryTest


class SavedFollowingTest(unittest.TestCase):
    def example(self):
        x = FollowingRecoveryTest.example(origin=4260000.)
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


if __name__ == '__main__':
    unittest.main()
