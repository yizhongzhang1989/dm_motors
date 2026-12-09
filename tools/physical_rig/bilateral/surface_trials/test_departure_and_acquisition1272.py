import math
import unittest

import positive_departure_free26 as original
import positive_departure_settle26 as profile
from release_observation_finish import finish_window


class DepartureAndAcquisitionTest(unittest.TestCase):
    def test_padding_preserves_actual_five_seconds_and_uses_later_origin(self):
        result = finish_window([10., 10.00144], active_deadline=32., stop_deadline=35.)
        self.assertAlmostEqual(result['evaluation_end'], 15.00144)
        self.assertAlmostEqual(result['finish_not_before'], 15.02144)
        self.assertEqual(result['measurement_seconds'], 5.)

    def test_padding_cannot_extend_original_deadline(self):
        with self.assertRaises(ValueError):
            finish_window([27.], active_deadline=32., stop_deadline=35.)

    def test_invalid_or_missing_release_evidence(self):
        for origins in [[], [math.nan], [math.inf]]:
            with self.assertRaises(ValueError):
                finish_window(origins, active_deadline=32., stop_deadline=35.)

    def test_original_departure_is_preserved_until_braking(self):
        for i in range(9501):
            self.assertEqual(profile.displacement(i/500., 0.),
                             original.displacement(i/500., 0.))

    def test_continuous_braking_speed_and_all_targets_fit_original_guard(self):
        positions = [profile.displacement(i/500., 0.) for i in range(13001)]
        speeds = [(b-a)*500 for a, b in zip(positions, positions[1:])]
        self.assertGreaterEqual(min(speeds), -1e-10)
        self.assertLessEqual(max(speeds), .020+1e-10)
        self.assertLess(max(positions)+2*profile.POSITION_BIN, .4)
        for t, speed in [(1., 0.), (2., .020), (19., .020), (20., 0.)]:
            eps = 1e-5
            left = (profile.displacement(t, 0.)-profile.displacement(t-eps, 0.))/eps
            right = (profile.displacement(t+eps, 0.)-profile.displacement(t, 0.))/eps
            self.assertAlmostEqual(left, speed, places=7)
            self.assertAlmostEqual(right, speed, places=7)
        targets = [profile.target_at(i, 53286, 0.) for i in range(13001)]
        self.assertTrue(all(x == targets[10000] for x in targets[10000:]))
        self.assertAlmostEqual(profile.displacement(18.5, 0.)-profile.displacement(13., 0.), .110)

    def test_wrong_entry_and_native_range_are_rejected(self):
        with self.assertRaises(ValueError):
            profile.target_at(5000, 53286, .006)
        with self.assertRaises(ValueError):
            profile.target_at(13000, 65530, 0.)
        with self.assertRaises(ValueError):
            profile.target_at(13001, 53286, 0.)


if __name__ == '__main__':
    unittest.main()
