import unittest

import free_long_slow as baseline
import free_long_slow_moderate as candidate


class ModerateLoaderTest(unittest.TestCase):
    def test_exact_only_damping_change_all_commands(self):
        for index in range(13001):
            old = baseline.target_at(index, 60000)
            new = candidate.target_at(index, 60000)
            self.assertEqual(int(old['kd'] * 4095 / 5), 164)
            self.assertEqual(int(new['kd'] * 4095 / 5), 655)
            self.assertEqual(int(new['kp'] * 4095 / 500), 82)
            new['kd'] = old['kd']
            self.assertEqual(new, old)

    def test_geometry_and_input_validation_reused(self):
        self.assertIs(candidate.entry, baseline.entry)
        self.assertIs(candidate.position_bounds, baseline.position_bounds)
        self.assertEqual(candidate.MOTION_WINDOWS, baseline.MOTION_WINDOWS)
        for index, anchor in [(-1, 60000), (13001, 60000), (0, 65536), (0., 60000)]:
            with self.assertRaises(ValueError):
                candidate.target_at(index, anchor)


if __name__ == '__main__':
    unittest.main()
