"""Check equal native net magnitude in both directions, including zero bias."""
import unittest
import b_hold41_probe as positive
import b_reverse_hold41_probe as negative


class TestReverseHold41(unittest.TestCase):
    def test_native_magnitude_and_unchanged_limits(self):
        rows = negative.plan_rows()
        codes = [int((r['torque']+10)*4095/20) for r in rows]
        self.assertEqual(codes, [2047, 2050, 2009, 2009, 2047])
        self.assertEqual([int(r['kd']*4095/5) for r in rows], [819]*5)
        bias = 819*5/4095*(2047*100/4095-50)
        plus = int((positive.plan_rows()[2]['torque']+10)*4095/20)*20/4095-10+bias
        minus = codes[2]*20/4095-10+bias
        self.assertAlmostEqual(minus, -.20024420024420025, places=12)
        self.assertAlmostEqual(plus, -minus, places=12)
        self.assertAlmostEqual(codes[1]*20/4095-10+bias, 0., places=12)
        self.assertEqual([i for i,(a,b) in enumerate(zip(positive.plan_rows(),rows)) if a!=b], [2,3])
        for key in ('DURATION','DRIVE_AFTER','TRANSIT','MAX_TRAVEL'):
            self.assertEqual(getattr(positive,key),getattr(negative,key))

    def test_reject_undefined_direction(self):
        for direction in (True, False, 1, 0, -2, -1., None):
            with self.assertRaises(ValueError):
                negative.plan_rows(direction)


if __name__ == '__main__':
    unittest.main()
