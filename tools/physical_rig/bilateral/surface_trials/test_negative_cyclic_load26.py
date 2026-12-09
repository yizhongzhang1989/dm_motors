import math
import unittest
import negative_cyclic_load26 as p
import negative_stepped_entry30_cycle26 as old


class CyclicLoadTest(unittest.TestCase):
    def test_executed_prefix_and_original_envelope(self):
        for gap in (.15, .23, .30):
            for i in range(5001):
                self.assertEqual(p.target_at(i, 53529, gap), old.target_at(i, 53529, gap))
            values = [p.displacement(i / 500., gap) for i in range(13001)]
            self.assertGreaterEqual(min(values), 0.)
            self.assertLessEqual(max(values), gap + .058 + 1e-12)
            self.assertLess(max(values) + p.POSITION_BIN, p.LOCAL_TRAVEL)
            targets = [p.target_at(i, 53529, gap) for i in range(13001)]
            self.assertTrue(all(x['velocity'] == x['torque'] == 0. for x in targets))
            self.assertTrue(all(x['kp'] == targets[0]['kp'] and
                                x['kd'] == targets[0]['kd'] for x in targets))

    def test_two_identical_encoded_cycles_and_terminal_hold(self):
        for gap in (.15, .23, .30):
            for i in range(5000, 8501):
                self.assertEqual(p.target_at(i, 53529, gap), p.target_at(i + 3500, 53529, gap))
            for i in range(12000, 13001):
                self.assertEqual(p.target_at(i, 53529, gap), p.target_at(5000, 53529, gap))
            for lo, hi in p.BRANCH_WINDOWS:
                values = [p.displacement(i / 500., gap) for i in range(round(lo * 500), round(hi * 500) + 1)]
                sign = 1 if lo in (10., 17.) else -1
                self.assertTrue(all(sign * (b - a) >= -1e-12 for a, b in zip(values, values[1:])))
                self.assertAlmostEqual(abs(values[-1] - values[0]), .008)
        self.assertLess(math.pi * p.EXTRA / p.CYCLE_PERIOD, 1.875 * old.EXTRA / 2.)

    def test_invalid_inputs_and_native_wrap_rejected(self):
        for i in (-1, 13001, True, 1.):
            with self.assertRaises(ValueError): p.target_at(i, 53529, .23)
        for anchor in (-1, 65536, True, 53529.):
            with self.assertRaises(ValueError): p.target_at(0, anchor, .23)
        with self.assertRaises(ValueError): p.target_at(6750, 65500, .30)
        for t in (-.001, 26.001, float('nan'), float('inf')):
            with self.assertRaises(ValueError): p.displacement(t, .23)
        for gap in (.149, .301, float('nan')):
            with self.assertRaises(ValueError): p.displacement(16., gap)

    def test_original_physical_guards_and_no_admission(self):
        self.assertIs(p.physical_sample, old.physical_sample)
        self.assertIs(p.physical_bounds, old.physical_bounds)
        pose = {1: 6.277, 2: p.LOWER + .23, 3: 7.9}
        evidence = p.entry(pose)
        self.assertFalse(evidence['hardware_admission'])
        self.assertFalse(evidence['contact_proven'])
        self.assertEqual(evidence['stationary_command_segments'], [[24., 26.]])
        for position, velocity in ((p.LOWER - .051, 0.), (pose[2] + .401, 0.),
                                   (p.LOWER + .01, .201), (pose[2], .501)):
            with self.assertRaises(ValueError): p.physical_sample(2, position, pose[2], velocity)


if __name__ == '__main__':
    unittest.main()
