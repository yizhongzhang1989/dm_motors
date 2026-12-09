import unittest
import numpy as np
from free_long_slow_metrics import analyze
from free_long_slow import displacement


class Metrics(unittest.TestCase):
    def samples(self):
        t = np.arange(13001)/500
        q = np.array([displacement(float(v)) for v in t])
        return {a: np.column_stack((t, q*(1 if a == 3 else -1), t*0, t*0))
                for a in (1, 2, 3)}

    def test_ideal_velocity_and_no_lightness_claim(self):
        r = analyze(self.samples(), 0.)
        self.assertTrue(r['all_primary_motion_passed'])
        self.assertEqual(len(r['windows']), 1)
        self.assertFalse(r['lightness_qualified'])
        self.assertTrue(all(w['actual_A_speed_match']['fraction'] == 1. for w in r['windows']))

    def test_stopped_slave_fails(self):
        data = self.samples(); data[2][:, 1] = 0
        r = analyze(data, 0.)
        self.assertFalse(r['all_primary_motion_passed'])
        self.assertTrue(all(w['axes'][2]['motion']['uniform_fraction'] == 0. for w in r['windows']))

    def test_missing_coverage_rejected(self):
        data = self.samples();data[2] = data[2][::20]
        with self.assertRaises(ValueError): analyze(data, 0.)


if __name__ == '__main__': unittest.main()
