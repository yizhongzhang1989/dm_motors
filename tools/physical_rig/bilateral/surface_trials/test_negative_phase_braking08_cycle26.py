import unittest

import negative_near_two_plateau_cycle26 as original
import negative_phase_braking08_cycle26 as candidate


class PhaseBraking08Tests(unittest.TestCase):
    def test_complete_input_and_scored_windows_are_preserved(self):
        for clearance in (.02, .0301, .04):
            for index in range(13001):
                before = original.target_at(index, 54362, clearance)
                after = candidate.target_at(index, 54362, clearance)
                before.pop('kd'); after.pop('kd')
                self.assertEqual(before, after)
        self.assertEqual(candidate.PLATEAU_WINDOWS, original.PLATEAU_WINDOWS)
        self.assertEqual(candidate.MOTION_WINDOWS, original.MOTION_WINDOWS)
        self.assertEqual(candidate.DURATION, 26.)
        self.assertEqual(candidate.C_RELEASE_DIRECTION, -1)

    def test_loading_and_full_speed_departure_use_declared_codes(self):
        codes = [candidate.damping_code(i) for i in range(13001)]
        self.assertEqual(set(codes[:9001]), {164})
        self.assertEqual(set(codes[9250:]), {655})
        self.assertTrue(all(a <= b for a, b in zip(codes, codes[1:])))
        self.assertLessEqual(max(b-a for a, b in zip(codes, codes[1:])), 4)
        for i, code in enumerate(codes):
            target = candidate.target_at(i, 54362, .03)
            self.assertEqual(int(target['kd'] / 5 * 4095), code)

    def test_physical_boundaries_are_the_original_functions(self):
        self.assertIs(candidate.physical_bounds, original.physical_bounds)
        self.assertIs(candidate.physical_sample, original.physical_sample)
        self.assertIs(candidate.physical_entry, original.physical_entry)

    def test_invalid_time_anchor_and_clearance_are_rejected(self):
        for index in (-1, 13001, True, 1.5):
            with self.assertRaises(ValueError):
                candidate.target_at(index, 54362, .03)
        for anchor, clearance in [(True, .03), (65536, .03), (54362, .019), (54362, .041)]:
            with self.assertRaises(ValueError):
                candidate.target_at(0, anchor, clearance)


if __name__ == '__main__':
    unittest.main()
