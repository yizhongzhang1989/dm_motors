import unittest
import near_contact_exit26 as p
import negative_stepped_entry30_cycle26 as prior


class WithdrawalTest(unittest.TestCase):
    def test_finite_geometry_and_native_commands(self):
        for t, expected in [(0, 0), (1, 0), (3, -.01), (23, -.21),
                            (25, -.24), (26, -.26)]:
            self.assertAlmostEqual(p.displacement(t, .005), expected)
        raw = [p.displacement(i / 500., .005) for i in range(13001)]
        self.assertTrue(all(-.020000001 <= (b-a)*500 <= 0
                            for a, b in zip(raw, raw[1:])))
        targets = [p.target_at(i, 54551, .005) for i in range(13001)]
        self.assertTrue(all(b['position'] <= a['position']
                            for a, b in zip(targets, targets[1:])))
        self.assertTrue(all(t['velocity'] == t['torque'] == 0 and
                            int(t['kp']*4095/500) == 82 and
                            int(t['kd']*4095/5) == 1638 for t in targets))
        self.assertLess(abs(targets[-1]['position']-targets[0]['position']+.26),
                        p.POSITION_BIN/2)
        for bad in [-1, 13001, True, 1.0]:
            with self.assertRaises(ValueError): p.target_at(bad, 54551, .005)
        with self.assertRaises(ValueError): p.target_at(13000, 1, .005)

    def test_entry_does_not_admit_contact_profile(self):
        pose = {1: 5.874, 2: p.LOWER+.0055, 3: 8.310}
        result = p.entry(pose)
        self.assertFalse(result['hardware_admission'])
        self.assertFalse(result['actual_motion_proven'])
        with self.assertRaises(ValueError): prior.entry(pose)
        for gap in [-.001, .0061, .15, float('nan')]:
            with self.assertRaises(ValueError): p.entry({**pose, 2: p.LOWER+gap})

    def test_physical_guards_are_inherited_and_independent(self):
        self.assertIs(p.physical_bounds, prior.physical_bounds)
        self.assertIs(p.physical_sample, prior.physical_sample)
        origin = p.LOWER+.005
        for position, velocity in [(origin, .201), (p.LOWER-.051, 0),
                                   (origin+.401, 0), (origin+.1, .501)]:
            with self.assertRaises(ValueError): p.physical_sample(2, position, origin, velocity)
        p.physical_sample(2, origin+.2, origin, .1)


if __name__ == '__main__':
    unittest.main()
