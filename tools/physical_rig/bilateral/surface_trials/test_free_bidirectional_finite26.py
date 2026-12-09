import math
import unittest
import free_bidirectional_finite26 as h


class FreeInputTest(unittest.TestCase):
    def test_full_geometry_and_encoded_grid(self):
        origins = {1: 6.1824, 2: -334.4189, 3: 7.9839}
        result = h.entry(origins)
        anchor = round((origins[3]+12.5)/h.POSITION_BIN)
        previous = None
        for i in range(13001):
            d = h.displacement(i/500.)
            row = h.target_at(i, anchor)
            code = int((row['position']+12.5)*65535/25)
            self.assertEqual(code, anchor+round(d/h.POSITION_BIN))
            self.assertEqual(int(row['kd']*4095/5), h.D_CODE)
            for a in (1, 2, 3):
                h.physical_sample(a, origins[a]+(d if a == 3 else -d), origins[a], 0.)
            if previous is not None:
                self.assertLessEqual(abs(d-previous)*500, .1+1e-10)
            previous = d
        self.assertFalse(result['hardware_admission'])
        self.assertGreater(h.displacement(26)-h.displacement(25.5), 4*h.POSITION_BIN)

    def test_original_limits_and_entry_headroom(self):
        origins = {1: 6., 2: h.LOWER+.15+.1+h.POSITION_BIN, 3: 8.}
        h.entry(origins)
        with self.assertRaises(ValueError):
            h.entry({**origins, 2: origins[2]-.5*h.POSITION_BIN})
        for a in (1, 2, 3):
            lo, hi = h.physical_bounds(a, origins[a])
            for p, v in [(lo-1e-9, 0.), (hi+1e-9, 0.), (origins[a], .500001), (math.nan, 0.)]:
                with self.assertRaises(ValueError):h.check_sample(a, p, origins[a], v)
        for i in [-1, 13001, 1.5, True]:
            with self.assertRaises(ValueError):h.target_at(i, 50000)


if __name__ == '__main__':unittest.main()
