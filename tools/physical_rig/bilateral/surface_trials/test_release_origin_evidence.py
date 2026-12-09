import unittest

from release_origin_evidence import confirmed_disabled_origin


class ReleaseOriginEvidenceTest(unittest.TestCase):
    def samples(self):
        return [(10.0003, 1)] + [(10.001 + i*.002, 0) for i in range(2502)]

    def assess(self, rows, origin=10.001):
        return confirmed_disabled_origin(rows, fd_sent=10.,
                                         parent_origin=origin, monitor_origin=origin)

    def test_inflight_enabled_sample_precedes_real_confirmation(self):
        result = self.assess(self.samples())
        self.assertEqual(result['origin'], 10.001)
        self.assertEqual(result['feedback_before_confirmation'],
                         [dict(time=10.0003, status=1)])
        self.assertGreaterEqual(result['last_raw'], 15.001)

    def test_transmit_time_cannot_substitute_for_confirmed_origin(self):
        with self.assertRaisesRegex(ValueError, 'runtime origin'):
            self.assess(self.samples(), origin=10.)

    def test_reenabled_sample_cannot_move_origin_to_later_disabled_sample(self):
        rows = self.samples()
        rows[500] = (rows[500][0], 1)
        with self.assertRaisesRegex(ValueError, 'after confirmed'):
            self.assess(rows)

    def test_short_tail_is_not_a_complete_five_second_window(self):
        with self.assertRaisesRegex(ValueError, 'complete five-second'):
            self.assess(self.samples()[:-4])


if __name__ == '__main__':
    unittest.main()
