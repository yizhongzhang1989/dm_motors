import unittest

from following_coverage import evaluate


def observations(deltas):
    return [dict(begin=i * .1, end=(i + 1) * .1, A_delta=a, B_delta=b)
            for i, (a, b) in enumerate(deltas)]


class CoverageTests(unittest.TestCase):
    def score(self, rows, **kwargs):
        return evaluate(rows, begin=0., end=len(rows) * .1,
                        direction=1, free_verified=True, **kwargs)

    def test_slow_actual_leader_is_not_bad_follower(self):
        result = self.score(observations([(.002, .002)] * 10))
        self.assertEqual(result['whole_window_following'], 'passed')
        self.assertEqual(result['following_at_requested_speed'], 'not_covered')
        self.assertEqual(result['requested_speed_coverage'], 0.)
        self.assertFalse(result['lightness_qualified'])

    def test_pauses_stay_in_denominator(self):
        result = self.score(observations([(.005, .005)] * 8 + [(0., 0.)] * 2))
        self.assertEqual(result['whole_window_good_fraction'], .8)
        self.assertEqual(result['whole_window_following'], 'failed')

    def test_reverse_is_counted_even_without_leader_progress(self):
        result = self.score(observations([(.005, .005)] * 99 + [(0., -.002)] * 2))
        self.assertEqual(result['counts']['reverse'], 2)
        self.assertEqual(result['whole_window_following'], 'failed')

    def test_missing_observation_does_not_become_a_shorter_success(self):
        rows = observations([(.005, .005)] * 10)
        rows[-1] = dict(begin=.9, end=1., completed=False)
        self.assertEqual(self.score(rows)['whole_window_following'], 'inconclusive')
        with self.assertRaises(ValueError):
            evaluate(rows[:-1], begin=0., end=1., direction=1, free_verified=True)

    def test_wrong_order_and_unverified_free_are_rejected(self):
        rows = observations([(.005, .005)] * 10)
        with self.assertRaises(ValueError):
            self.score(list(reversed(rows)))
        result = evaluate(rows, begin=0., end=1., direction=1, free_verified=False)
        self.assertEqual(result['whole_window_following'], 'inconclusive')

    def test_negative_motion_and_real_speed_failure(self):
        rows = observations([(-.005, -.001)] * 10)
        result = evaluate(rows, begin=0., end=1., direction=-1, free_verified=True)
        self.assertTrue(result['requested_speed_covered'])
        self.assertEqual(result['following_at_requested_speed'], 'failed')
        self.assertEqual(result['whole_window_following'], 'failed')


if __name__ == '__main__':
    unittest.main()
