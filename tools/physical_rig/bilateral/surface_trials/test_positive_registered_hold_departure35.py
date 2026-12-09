import unittest

import positive_registered_hold_departure35 as plan
import positive_k200_near_single_hold26_damped as held
import positive_full_cycle35_p164 as previous


class RegisteredHoldDepartureTest(unittest.TestCase):
    def test_exact_loading_then_complete_original_withdrawal(self):
        anchor=round((7.976885324576958+12.5)/plan.POSITION_BIN)
        for gap in [plan.ENTRY_MIN, .0005551816506681462, plan.ENTRY_MAX]:
            pos={1:6.186173915863037,2:plan.UPPER-gap,3:7.976885324576958}
            geometry=plan.entry(pos)
            self.assertTrue(geometry['registered_entry']['geometry_ready'])
            self.assertFalse(geometry['contact_proven'])
            for i in range(13001):
                delta=plan.displacement(i/500.,gap);target=plan.target_at(i,anchor,gap)
                if i<=7500:self.assertEqual(target,held.target_at(i,anchor,gap))
                self.assertEqual(int(target['kp']*4095/500),82)
                self.assertEqual(int(target['kd']*4095/5),1638)
                for a,sign in [(1,-1),(2,-1),(3,1)]:
                    plan.physical_sample(a,pos[a]+sign*delta,pos[a],sign*geometry['nominal_command_speed_max'])
                self.assertLess(abs(delta)+2*plan.POSITION_BIN,.4)
            self.assertAlmostEqual(plan.displacement(26.,gap)-plan.displacement(15.,gap),.350)
            for i in range(7500,13001):
                t=i/500.
                self.assertAlmostEqual(plan.displacement(t,gap)-plan.displacement(15.,gap),previous.displacement(t,.2)-previous.displacement(15.,.2))

    def test_rejects_unregistered_entry_even_within_old_six_mrad_range(self):
        for gap in [.0,.0001,.002,.006,.02]:
            with self.assertRaises(ValueError):plan.entry({1:6.18,2:plan.UPPER-gap,3:7.97})

    def test_no_protection_limit_change(self):
        for k in ['TRAVEL','LOCAL_TRAVEL','PENETRATION_LIMIT','MIN_CLEARANCE','WITHDRAWAL','WITHDRAWAL_SPEED','PLATEAU_WINDOWS','MOTION_WINDOWS']:
            self.assertEqual(getattr(plan,k),getattr(previous,k))
        self.assertIs(plan.physical_sample,previous.physical_sample)
        self.assertIs(plan.physical_bounds,previous.physical_bounds)


if __name__ == '__main__':
    unittest.main()
