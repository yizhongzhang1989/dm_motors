import unittest
import negative_step8_terminal_hold26 as held
import negative_step8_entry30_cycle26 as actual


class TerminalHoldTest(unittest.TestCase):
    def test_actual_loading_prefix_and_terminal_command(self):
        for gap in (0., .22, .30):
            for i in range(9001):
                self.assertEqual(held.target_at(i, 53010, gap),
                                 actual.target_at(i, 53010, gap))
            terminal = actual.target_at(9000, 53010, gap)
            for i in range(9001, 13001):
                self.assertEqual(held.target_at(i, 53010, gap), terminal)
            self.assertAlmostEqual(held.displacement(26., gap), gap + .048)
        self.assertEqual(held.C_RELEASE_DIRECTION, 1)
        self.assertEqual(held.MOTION_WINDOWS, ())
        for bad in (-1, 13001, True, 1.):
            with self.assertRaises(ValueError): held.target_at(bad, 53010, .22)
        for bad in (-.001, 26.001, float('nan')):
            with self.assertRaises(ValueError): held.displacement(bad, .22)

    def test_physical_guards_and_no_unobserved_contact_claim(self):
        self.assertIs(held.physical_sample, actual.physical_sample)
        self.assertIs(held.physical_bounds, actual.physical_bounds)
        pose = {1: 6.44, 2: held.LOWER + .22, 3: 7.72}
        result = held.entry(pose)
        self.assertFalse(result['actual_stationary_contact_proven'])
        self.assertFalse(result['hardware_admission'])
        self.assertNotIn('intended_final_direction_A_B', result)
        for q,v in ((held.LOWER-.051, 0.), (pose[2]+.401, 0.),
                    (held.LOWER+.01, .201), (pose[2], .501)):
            with self.assertRaises(ValueError): held.physical_sample(2,q,pose[2],v)


if __name__ == '__main__': unittest.main()
