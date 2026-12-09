import unittest

from observation_window_preflight import check


class WindowPreflightTests(unittest.TestCase):
    def setUp(self):
        self.capture = {'A_output': [0., 31.2], 'B_output': [0., 31.2],
                        'C_output': [0., 26.]}

    def test_release_endpoint_cannot_bracket_a_hold_ending_at_same_time(self):
        result = check([23., 26.], self.capture)
        self.assertFalse(result['passed'])
        self.assertFalse(result['checks']['C_output']['right_bracket_possible'])
        self.assertTrue(result['checks']['A_output']['right_bracket_possible'])

    def test_interior_hold_has_room_for_both_brackets(self):
        result = check([22.5, 25.5], self.capture)
        self.assertTrue(result['passed'])
        self.assertTrue(result['actual_sample_coverage_still_required'])
        self.assertEqual(result['performance_credit'], 0)

    def test_missing_left_bracket_is_also_rejected(self):
        self.assertFalse(check([0., 3.], self.capture)['passed'])

    def test_larger_gap_and_nonfinite_schedule_are_not_accepted(self):
        with self.assertRaises(ValueError):
            check([22.5, 25.5], self.capture, maximum_gap_s=.021)
        with self.assertRaises(ValueError):
            check([22.5, 25.5], {'C_output': [0., float('inf')]})


if __name__ == '__main__':
    unittest.main()
