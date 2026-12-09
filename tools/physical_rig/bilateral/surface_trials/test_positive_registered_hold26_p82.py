import unittest
import positive_registered_hold26_p82 as current
import positive_k200_near_single_hold26_damped as original


class HeldGeometryTests(unittest.TestCase):
    def test_exact_original_targets_and_endpoint(self):
        self.assertIs(current.target_at, original.target_at)
        self.assertIs(current.displacement, original.displacement)
        for gap in (25/65535, .0008583199871736724, .0013351644269050666):
            for i in range(13001):
                self.assertEqual(current.target_at(i, 54571, gap), original.target_at(i, 54571, gap))
        with self.assertRaises(ValueError):
            current.target_at(13001, 54571, .001)

    def test_imported_guard_is_current_not_old_globals(self):
        original.check_sample(1, .41, 0., 0.)
        for axis in (1, 3):
            current.check_sample(axis, .4, 0., 0.)
            for position in (.4000001, -.4000001, .41):
                with self.assertRaises(ValueError):
                    current.check_sample(axis, position, 0., 0.)
            self.assertEqual(current.position_bounds(axis, 0.), (-.4, .4))

    def test_B_contact_boundary_and_near_speed(self):
        origin = current.UPPER - .001
        current.check_sample(2, current.UPPER + .05, origin, .2)
        for position, speed in ((current.UPPER + .050001, 0.), (origin, .200001)):
            with self.assertRaises(ValueError):
                current.check_sample(2, position, origin, speed)

    def test_entry_window_and_native_headroom(self):
        positions = {1: 5.86, 2: current.UPPER-.001, 3: 8.31}
        result = current.entry(positions)
        self.assertEqual(result['terminal_hold'], [22.98, 25.98])
        self.assertEqual(result['spatial_bounds'][1], (positions[1]-.4, positions[1]+.4))
        for invalid in ({**positions, 2:current.UPPER-.288}, {**positions, 3:12.2}):
            with self.assertRaises(ValueError):
                current.entry(invalid)


if __name__ == '__main__':
    unittest.main()
