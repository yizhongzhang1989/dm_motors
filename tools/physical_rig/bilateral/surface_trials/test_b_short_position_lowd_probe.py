import math
import unittest
import b_short_position_lowd_probe as p


class ProfileTest(unittest.TestCase):
    def test_native_codes_and_no_anchor_wrap(self):
        for anchor in (1, 2000, 32766, 32767, 32768, 65534-p.STEP_CODES):
            rows = p.plan_rows(anchor)
            self.assertEqual([x['time'] for x in rows], [0., .002, .3, .4, 1.2])
            self.assertEqual([math.floor((x['position']+12.5)*65535/25) for x in rows],
                             [anchor, anchor, anchor+79, anchor+79, anchor+79])
            self.assertTrue(all(math.floor(x['kp']*4095/500) == 82 and
                                math.floor(x['kd']*4095/5) == 491 for x in rows))
            self.assertEqual([math.floor((x['torque']+10)*4095/20) for x in rows],
                             [2047, 2049, 2049, 2049, 2047])
            self.assertEqual(rows[0]['velocity'], 0.)
            self.assertEqual(rows[0]['torque'], 0.)

    def test_stationary_native_bias_cancellation(self):
        self.assertAlmostEqual(491*5/4095*(2047*100/4095-50)+2049*20/4095-10, 5.96337594e-6, places=12)
        self.assertLess(79*25/65535*(82*500/4095), .8)
        self.assertLess(p.TRANSIT, p.MAX_TRAVEL)

    def test_rejects_ambiguous_or_out_of_range_input(self):
        for anchor in (True, 32767., -1, 0, 65535, float('nan')):
            with self.assertRaises(ValueError):
                p.plan_rows(anchor)
        for direction in (-1, 0, True, 1.):
            with self.assertRaises(ValueError):
                p.plan_rows(32767, direction)


if __name__ == '__main__':
    unittest.main()
