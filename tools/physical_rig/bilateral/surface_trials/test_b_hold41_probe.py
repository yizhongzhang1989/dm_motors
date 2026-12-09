"""Verify sustained input is distinct from the earlier short priming input."""
import unittest
import b_low_speed_hysteresis_probe as previous
import b_hold41_probe as candidate


class TestHold41(unittest.TestCase):
    def test_native_amplitude_and_only_postprime_difference(self):
        primed = previous.plan_rows('prime41_to31')
        held = candidate.plan_rows()
        self.assertEqual([i for i,(a,b) in enumerate(zip(primed,held)) if a!=b],[3])
        self.assertEqual([int((r['torque']+10)*4095/20) for r in held],[2047,2050,2091,2091,2047])
        self.assertEqual([int(r['kd']*4095/5) for r in held],[819]*5)
        net = 819*5/4095*(2047*100/4095-50)+2091*20/4095-10
        self.assertAlmostEqual(net,.20024420024420025,places=12)
        self.assertEqual(held[2]['torque'],held[3]['torque'])
        self.assertEqual(held[-1]['torque'],0.)
        self.assertEqual((candidate.DURATION,candidate.DRIVE_AFTER,candidate.TRANSIT,candidate.MAX_TRAVEL),(1.2,.3,.03,.20))

    def test_reject_undefined_direction(self):
        for direction in (True,False,-1,0,2,1.,None):
            with self.assertRaises(ValueError):
                candidate.plan_rows(direction)


if __name__ == '__main__':
    unittest.main()
