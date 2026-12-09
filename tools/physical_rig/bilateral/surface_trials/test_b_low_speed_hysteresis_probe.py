"""Check prospective input distinction in the actual floor-encoded MIT space."""
import unittest
import b_low_speed_hysteresis_probe as p


class TestProbe(unittest.TestCase):
    def test_native_input_and_only_priming_difference(self):
        cold, prime = [p.plan_rows(name) for name in p.PROFILES]
        self.assertEqual([a for a, b in zip(cold, prime) if a != b], [cold[2]])
        for rows, expected in ((cold, [2047,2050,2081,2081,2047]),
                               (prime, [2047,2050,2091,2081,2047])):
            self.assertEqual([r['time'] for r in rows], [0.,.002,.3,.4,1.2])
            self.assertEqual([int((r['torque']+10)*4095/20) for r in rows], expected)
            for row, code in zip(rows, expected):
                self.assertEqual((row['axis'], row['position'], row['velocity'], row['kp']), (2,0.,0.,0.))
                self.assertEqual(int(row['kd']*4095/5), 819)
                # This combines native velocity-code floor and FF floor.
                net = 819*5/4095*(2047*100/4095-50)+code*20/4095-10
                self.assertAlmostEqual(net, (code-2050)*20/4095)
                self.assertLess(abs(row['torque']), .3)
        self.assertAlmostEqual(31*20/4095, .1514041514041514)
        self.assertAlmostEqual(41*20/4095, .20024420024420025)

    def test_reject_undefined_or_mirrored_hardware_inputs(self):
        for name in ('', 'cold', None, 1):
            with self.assertRaises(ValueError): p.plan_rows(name)
        for direction in (True, False, -1, 0, 2, 1.):
            with self.assertRaises(ValueError): p.plan_rows('cold31', direction)


if __name__ == '__main__':
    unittest.main()
