import unittest
import negative_terminal_hold26 as held
import negative_stepped_entry30_cycle26 as prior


class TerminalHoldTest(unittest.TestCase):
    def test_existing_approach_and_constant_terminal_command(self):
        for gap in [.15, .212, .30]:
            for index in range(5001):
                self.assertEqual(held.target_at(index, 53900, gap),
                                 prior.target_at(index, 53900, gap))
            last = held.target_at(5000, 53900, gap)
            self.assertTrue(all(held.target_at(i, 53900, gap) == last
                                for i in range(5000, 13001)))
            self.assertAlmostEqual(held.displacement(26., gap), gap+.05)
        for index in [-1, 13001, True, 2.0]:
            with self.assertRaises(ValueError): held.target_at(index, 53900, .212)

    def test_original_physical_limits_and_held_semantics(self):
        self.assertIs(held.physical_sample, prior.physical_sample)
        self.assertIs(held.physical_bounds, prior.physical_bounds)
        entry = held.entry({1: 6.082, 2: held.LOWER+.212, 3: 8.082})
        self.assertEqual(entry['second_plateau'], None)
        self.assertEqual(held.MOTION_WINDOWS, ())
        self.assertEqual(entry['held_before_release_window'], [24., 26.])
        self.assertFalse(entry['contact_proven'])
        self.assertFalse(entry['actual_stationary_contact_proven'])
        self.assertFalse(entry['hardware_admission'])
        with self.assertRaises(ValueError):
            held.entry({1: 6.082, 2: held.LOWER+.005, 3: 8.082})


if __name__ == '__main__':
    unittest.main()
