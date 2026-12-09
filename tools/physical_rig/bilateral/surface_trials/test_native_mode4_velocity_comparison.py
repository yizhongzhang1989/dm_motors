import unittest
from native_mode4_move_proof import MoveProof
from test_native_mode4_move import feedback
import test_native_mode4_recovery as recovery


class VelocityComparisonTest(unittest.TestCase):
    def configured(self):
        p=MoveProof();p.configure_integral_comparison();p.configure_velocity_comparison();return p

    def test_old_default_and_unrelated_axis_remain_point_one(self):
        for a in(1,2,3):
            with self.subTest(axis=a),self.assertRaisesRegex(RuntimeError,'Measured velocity'):
                MoveProof().frame('RX',0,feedback(a,velocity=.13431),1000000000,1.)
        p=self.configured()
        self.assertEqual(p.velocity_limits,{1:.2,2:.1,3:.2})
        with self.assertRaisesRegex(RuntimeError,'Measured velocity'):
            p.frame('RX',0,feedback(2,velocity=.13431),1000000000,1.)

    def test_only_explicit_short_unarmed_integral_profile_can_change(self):
        with self.assertRaises(RuntimeError):MoveProof().configure_velocity_comparison()
        p=MoveProof(3.2);p.integral_expected=0
        with self.assertRaises(RuntimeError):p.configure_velocity_comparison()
        p=MoveProof();p.configure_integral_comparison();p.armed_at=1.
        with self.assertRaises(RuntimeError):p.configure_velocity_comparison()
        p=self.configured()
        with self.assertRaises(RuntimeError):p.configure_velocity_comparison()

    def test_point_two_rejects_ac_excess_even_after_disabled_confirmation(self):
        for a in(1,3):
            p=self.configured();p.coff=900000000
            p.frame('RX',0,feedback(a,velocity=-.15873),1000000000,1.)
            with self.subTest(axis=a),self.assertRaisesRegex(RuntimeError,'Measured velocity'):
                p.frame('RX',0,feedback(a,velocity=-.23199),1002000000,1.002)

    def test_restoration_still_waits_for_point_one_velocity(self):
        o=recovery.RecoveryGateTest().ready();o.p.configure_integral_comparison();o.p.configure_velocity_comparison()
        o.p.latest[1]['velocity']=.15873
        self.assertFalse(o.recovery_ready(1.001))
        o.p.latest[1]['velocity']=.08547
        self.assertTrue(o.recovery_ready(1.001))


if __name__=='__main__':unittest.main(verbosity=2)
