"""Pre-GO coverage boundaries; no ROS, processes or motor operations."""
import copy
import unittest
import free_burden_start_reverse26 as profile
from unloaded_observation_timing import verify_initial_coverage


class ObservationTimingTests(unittest.TestCase):
    def window(self):
        return [dict(requested=100., duration=2.05, session_duration=2.1,
                     reply=100.001, last={'rx_steady': 100_010_000_000})]

    def test_existing_driver_cap_covers_entire_first_leg(self):
        r = verify_initial_coverage(self.window(), 100.15)
        self.assertAlmostEqual(r['startup_end'], r['measurement_end'])
        self.assertAlmostEqual(profile.STARTUP_START+profile.STARTUP_DURATION, 1.9)
        self.assertAlmostEqual(profile.displacement(1.9, .3), .0625)
        self.assertAlmostEqual(profile.displacement(2.5, .3), .0625)
        self.assertEqual(profile.PRECONDITION_WINDOWS[0], (0., .4))

    def test_delayed_go_rejected_without_extending_observation(self):
        w = self.window()
        original = copy.deepcopy(w)
        with self.assertRaisesRegex(ValueError, 'cannot cover complete startup'):
            verify_initial_coverage(w, 100.151)
        self.assertEqual(w, original)

    def test_old_short_session_cannot_claim_new_coverage(self):
        w = self.window()
        w[0].update(duration=2., session_duration=2.05)
        with self.assertRaises(ValueError):
            verify_initial_coverage(w, 100.09)

    def test_no_observation_and_unbounded_sessions_rejected(self):
        for change in ({'reply': None}, {'last': None}, {'session_duration': 2.2},
                       {'requested': float('nan')}):
            w = self.window(); w[0].update(change)
            with self.assertRaises(ValueError):
                verify_initial_coverage(w, 100.09)
        for go in (99.999, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                verify_initial_coverage(self.window(), go)
        with self.assertRaises(ValueError):
            verify_initial_coverage([], 100.09)
        with self.assertRaises(ValueError):
            verify_initial_coverage(self.window()*2, 100.09)


if __name__ == '__main__':
    unittest.main()
