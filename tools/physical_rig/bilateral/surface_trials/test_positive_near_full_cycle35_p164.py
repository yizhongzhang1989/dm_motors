import math
import unittest

import positive_full_cycle35_p164 as original
import positive_near_full_cycle35_p164 as near


class NearFullCycleTest(unittest.TestCase):
    def test_full_plan_at_entry_boundaries_and_measured_pose(self):
        anchor = round((8.002938270568848+12.5)/near.POSITION_BIN)
        for gap in [near.ENTRY_MIN, .023290777353793146, near.ENTRY_MAX]:
            positions = {1:6.159829610725776, 2:near.UPPER-gap, 3:8.002938270568848}
            geometry = near.entry(positions)
            self.assertLess(geometry['maximum_command_excursion']+2*near.POSITION_BIN, .4)
            last = None
            for i in range(13001):
                t = i/500
                delta = near.displacement(t, gap)
                target = near.target_at(i, anchor, gap)
                self.assertEqual(int(target['kp']*4095/500), 164)
                self.assertEqual(int(target['kd']*4095/5), 1638)
                self.assertEqual(target['velocity'], 0.)
                self.assertEqual(target['torque'], 0.)
                for a, sign in [(1,-1), (2,-1), (3,1)]:
                    near.physical_sample(a, positions[a]+sign*delta, positions[a],
                                         sign*geometry['nominal_command_speed_max'])
                if last is not None:
                    self.assertLessEqual(abs(delta-last)/.002, near.WITHDRAWAL_SPEED+1e-10)
                last = delta
            self.assertAlmostEqual(near.displacement(26., gap)-near.displacement(15., gap), .350)
            self.assertAlmostEqual(near.displacement(25.5,gap)-near.displacement(23.,gap), 2.5/30.)
            self.assertEqual(near.displacement(11.5,gap), near.displacement(14.5,gap))

    def test_original_bounds_unchanged(self):
        for k in ['TRAVEL','LOCAL_TRAVEL','PENETRATION_LIMIT','MIN_CLEARANCE','P_CODE','D_CODE','PHASES','PLATEAU_WINDOWS','MOTION_WINDOWS','WITHDRAWAL','WITHDRAWAL_SPEED']:
            self.assertEqual(getattr(near,k),getattr(original,k))
        positions={1:6.16,2:near.UPPER-.0233,3:8.003}
        for a,p in positions.items():self.assertEqual(near.physical_bounds(a,p),original.physical_bounds(a,p))

    def test_invalid_entry_and_time_rejected(self):
        for gap in [.014999,.045001,float('nan'),float('inf'),True]:
            with self.assertRaises(ValueError):near.displacement(0.,gap)
        for t in [-.001,26.001,float('nan')]:
            with self.assertRaises(ValueError):near.displacement(t,.0233)

    def test_near_speed_penetration_and_travel_rejected(self):
        p=near.UPPER-.0233
        for q,v in [(p,.20001),(near.UPPER+.05001,0.),(p-.40001,0.)]:
            with self.assertRaises(ValueError):near.physical_sample(2,q,p,v)
        with self.assertRaises(ValueError):near.physical_sample(1,6.16,6.16,.50001)


if __name__ == '__main__':
    unittest.main()
