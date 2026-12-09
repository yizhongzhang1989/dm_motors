import unittest
import free_speed_sweep as H


class Sweep(unittest.TestCase):
    def test_integrated_legs_and_constant_interiors(self):
        for start, duration, rate in H.LEGS:
            self.assertAlmostEqual(H.leg_position(duration, duration, rate), .075*(1 if rate > 0 else -1))
        for lo, hi, rate in H.MOTION_WINDOWS:
            self.assertAlmostEqual(H.displacement(hi)-H.displacement(lo), rate*(hi-lo))
        self.assertAlmostEqual(H.displacement(26), -.04375)
        self.assertAlmostEqual((H.displacement(26)-H.displacement(25.5))/.5, -.05)

    def test_continuity_and_speed_bound(self):
        for start, duration, rate in H.LEGS:
            for t in (0, H.EDGE, duration-H.EDGE, duration):
                self.assertLess(abs(H.leg_position(t+1e-7, duration, rate)-H.leg_position(t-1e-7, duration, rate)), 3e-8)
        values = [H.displacement(i/500.) for i in range(13001)]
        self.assertAlmostEqual(min(values), H.MIN_DISPLACEMENT)
        self.assertAlmostEqual(max(values), H.MAX_DISPLACEMENT)
        self.assertLessEqual(max(abs(a-b)*500 for a,b in zip(values,values[1:])), .1+1e-12)

    def test_free_stroke_and_native_encoding(self):
        positions = {1:2.80575, 2:-334.39624, 3:11.36184}
        H.entry(positions)
        anchor = round((positions[3]+12.5)/H.POSITION_BIN)
        for i in range(13001): H.check_position(3, H.target_at(i, anchor)['position'], positions[3])
        for a, origin in positions.items():
            lo, hi = H.position_bounds(a, origin)
            for value in (lo-1e-6,hi+1e-6,float('nan')):
                with self.assertRaises(ValueError): H.check_position(a,value,origin)
        for distance in (.002, .26, .275):
            with self.assertRaises(ValueError): H.entry(positions | {2:H.LOWER+distance})
            with self.assertRaises(ValueError): H.entry(positions | {2:H.UPPER-distance})
        with self.assertRaises(ValueError): H.target_at(2500,65500)
        with self.assertRaises(ValueError): H.target_at(13000,10)


if __name__ == '__main__': unittest.main()
