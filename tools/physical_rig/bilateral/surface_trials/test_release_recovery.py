import unittest
import numpy as np

from release_recovery import describe


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(2501)/500
        self.band = 2*25/65535

    def test_large_monotone_recovery_has_no_reverse_excursion(self):
        x = .1*(1-np.exp(-self.t/.02))
        r = describe(self.t, x, band_rad=self.band)
        self.assertEqual(r['maximum_reverse_excursion_rad'], 0.)
        self.assertEqual(r['overshoot_beyond_terminal_rad'], 0.)
        expected = .02*np.log(.1/self.band)
        self.assertLessEqual(abs(r['settling_time_with_terminal_dwell_s']-expected), .002)
        self.assertAlmostEqual(r['full_range_rad'], .1)

    def test_oscillations_are_not_removed_by_terminal_reference(self):
        for frequency in (.5, 1, 5, 32, 100):
            x = .01*np.sin(2*np.pi*frequency*self.t)
            r = describe(self.t, x, band_rad=self.band)
            self.assertGreater(r['maximum_reverse_excursion_rad'], .016)
            self.assertIsNone(r['settling_time_with_terminal_dwell_s'])

    def test_drift_is_not_reported_as_settled(self):
        r = describe(self.t, .01*self.t, band_rad=self.band)
        self.assertEqual(r['maximum_reverse_excursion_rad'], 0.)
        self.assertIsNone(r['settling_time_with_terminal_dwell_s'])
        self.assertGreater(r['terminal_median_drift_rad'], .0049)

    def test_out_and_back_is_visible_even_without_net_displacement(self):
        x = .02*np.maximum(0, 1-abs(self.t-1))
        r = describe(self.t, x, band_rad=self.band)
        self.assertEqual(r['resolved_direction'], 0)
        self.assertAlmostEqual(r['maximum_reverse_excursion_rad'], .02)
        self.assertAlmostEqual(r['overshoot_beyond_terminal_rad'], .02)
        self.assertGreater(r['settling_time_with_terminal_dwell_s'], 1.9)

    def test_mirror_translation_and_time_origin(self):
        x = .01*(1-np.exp(-self.t/.05)) + .002*np.exp(-self.t)*np.sin(12*self.t)
        a = describe(self.t, x, band_rad=self.band)
        b = describe(1000+self.t, 300-x, band_rad=self.band)
        self.assertAlmostEqual(a['terminal_displacement_rad'], -b['terminal_displacement_rad'])
        self.assertEqual(a['resolved_direction'], -b['resolved_direction'])
        for key in ('maximum_reverse_excursion_rad', 'overshoot_beyond_terminal_rad',
                    'settling_time_with_terminal_dwell_s', 'terminal_range_rad'):
            self.assertAlmostEqual(a[key], b[key])

    def test_quantization_does_not_inflate_one_bin_into_large_reversal(self):
        x = np.where(np.arange(len(self.t)) % 2, 25/65535, 0.)
        r = describe(self.t, x, band_rad=self.band)
        self.assertAlmostEqual(r['maximum_reverse_excursion_rad'], 25/65535)
        self.assertEqual(r['settling_time_with_terminal_dwell_s'], 0.)

    def test_invalid_support_rejected(self):
        for t, q, band in [([], [], self.band), ([0, 0, 2], [0, 1, 0], self.band),
                           ([0, 1, 2], [0, float('nan'), 0], self.band),
                           ([0, 1, 2], [0, 1, 0], 0),
                           ([0, 1, 2], [0, 1], self.band),
                           ([0, .1, .2], [0, 0, 0], self.band)]:
            with self.assertRaises(ValueError):
                describe(t, q, band_rad=band)


if __name__ == '__main__':
    unittest.main()
