"""Direction, spatial envelope and rejection checks for a new finite task."""
import math
import unittest
import free_withdrawal_hold as H
from fixed_reverse_held_release import ReleaseBinding


class Withdrawal(unittest.TestCase):
    def setUp(self):
        self.positions = {1: 2.515, 2: H.LOWER+.003, 3: 11.669}

    def test_plan_direction_and_native_headroom(self):
        H.entry(self.positions)
        anchor = round((self.positions[3]+12.5)/H.POSITION_BIN)
        targets = [H.target_at(i, anchor) for i in range(13001)]
        self.assertTrue(all(a['position'] >= b['position'] for a, b in zip(targets, targets[1:])))
        for i in (0, 500, 4500, 6500, 8500, 13000):
            p = targets[i]['position']
            self.assertAlmostEqual(p-targets[0]['position'], H.displacement(i/500.), delta=H.POSITION_BIN/2)
            H.check_position(3, p, self.positions[3])
        self.assertEqual(H.displacement(26.), -.34)
        self.assertEqual(H.displacement(13.), -.30)
        self.assertLess(H.NOMINAL_SPEED_MAX, .071)

    def test_opposite_axis_directions(self):
        for axis in (1, 2, 3):
            origin = self.positions[axis]
            H.check_position(axis, origin+(.39 if axis != 3 else -.39), origin)
            with self.assertRaises(ValueError):
                H.check_position(axis, origin+(-.051 if axis != 3 else .051), origin)
            lo, hi = H.position_bounds(axis, origin)
            for p in (lo-1e-6, hi+1e-6, math.nan, math.inf):
                with self.assertRaises(ValueError): H.check_position(axis, p, origin)

    def test_old_free_or_approach_entry_rejected(self):
        for clearance in (-.006, .021, .26, .36):
            with self.assertRaises(ValueError): H.entry(dict(self.positions, **{}) | {2: H.LOWER+clearance})
        for axis, value in ((1, 12.11), (1, -12.46), (3, -12.11), (3, 12.46)):
            with self.assertRaises(ValueError): H.entry(self.positions | {axis: value})

    def test_invalid_native_targets(self):
        for index, anchor in ((-1, 63000), (13001, 63000), (True, 63000), (0, False), (13000, 100), (0, 65535)):
            with self.assertRaises(ValueError): H.target_at(index, anchor)

    def test_fixed_endpoint_retains_zero_timing_requirement(self):
        with self.assertRaises(ValueError): ReleaseBinding(100., direction_c=1)
        for when in (125.999, 126.005):
            with self.assertRaises(ValueError): ReleaseBinding(100., direction_c=-1).transition(when)
        p = ReleaseBinding(100., direction_c=-1)
        p.transition(126.001)
        self.assertFalse(p.verified['contact_witness'])
        self.assertFalse(p.verified['motion_witness'])
        with self.assertRaises(ValueError): p.propose({}, 126.002)


if __name__ == '__main__':
    unittest.main()
