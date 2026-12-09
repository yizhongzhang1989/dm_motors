import unittest

import local_contact_highrange_reverse as H
import local_contact_hold as G


class HighRangeInputTest(unittest.TestCase):
    def test_finite_plateaus_reversal_and_native_encoding(self):
        anchor = 63300
        targets = [H.target_at(i, anchor) for i in range(13001)]
        codes = [int((v['position']+12.5)/H.POSITION_BIN) for v in targets]
        for (lo, hi), level in zip(H.PLATEAU_WINDOWS, (.03, .06, -.04)):
            self.assertEqual(set(codes[round(lo*500):round(hi*500)+1]),
                             {anchor+round(level/H.POSITION_BIN)})
        self.assertEqual(set(codes[:501]), {anchor})
        self.assertLess(codes[-1], codes[0])
        self.assertLessEqual(max(abs(b-a) for a,b in zip(codes,codes[1:])), 1)
        self.assertTrue(all(b>=a for a,b in zip(codes[:6000],codes[1:6001])))
        self.assertTrue(all(b<=a for a,b in zip(codes[8000:],codes[8001:])))
        for v in targets:
            self.assertEqual(int(v['kp']*4095/500), 82)
            self.assertEqual(int(v['kd']*4095/5), 164)
            self.assertEqual(v['velocity'], 0.)
            self.assertEqual(v['torque'], 0.)

    def test_stationary_loader_original_conservative_bound(self):
        # Includes one bin of initial-reference uncertainty and the limiting
        # age6ms; this is not an assertion of moving/jammed mechanics.
        anchor = 63300
        p = anchor*H.POSITION_BIN-12.5
        largest = 0.
        for i in range(13001):
            v = H.target_at(i,anchor)
            for offset in [-H.POSITION_BIN,H.POSITION_BIN]:
                bound = ((v['kp']+500/4095)*
                         (abs(v['position']-p-offset)+H.POSITION_BIN+.5*.006)+
                         (v['kd']+5/4095)*(50/4095+100/4095)+20/4095)
                largest = max(largest,bound)
        self.assertLess(largest,.70)
        self.assertGreater(largest,.60)

    def test_geometry_and_invalid_input(self):
        q = {1:2.516, 2:H.LOWER+.003, 3:11.652}
        g = H.entry(q)
        self.assertEqual(g['spatial_bounds'], G.entry(q)['spatial_bounds'])
        self.assertAlmostEqual(g['nominal_command_speed_max'], .03125)
        self.assertEqual(g['actual_axis_travel_limit'], .05)
        for a in q:
            with self.assertRaises(ValueError):H.check_position(a,q[a]+.06,q[a])
        for i,a in [(13000,0),(6000,65534),(True,63300),(-1,63300),(13001,63300)]:
            with self.assertRaises(ValueError):H.target_at(i,a)
        for t in [-.001,26.001,float('nan'),True]:
            with self.assertRaises(ValueError):H.displacement(t)


if __name__=='__main__':unittest.main()
