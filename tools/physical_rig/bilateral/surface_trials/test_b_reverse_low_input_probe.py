"""Check opposite native net input without incorrectly negating FF alone."""
import unittest
import b_low_speed_hysteresis_probe as positive
import b_reverse_low_input_probe as negative


def native_net(row):
    kd = int(row['kd'] * 4095 / 5) * 5 / 4095
    velocity = int((row['velocity'] + 50) * 4095 / 100) * 100 / 4095 - 50
    torque = int((row['torque'] + 10) * 4095 / 20) * 20 / 4095 - 10
    return kd * velocity + torque


class TestReverseLowInput(unittest.TestCase):
    def test_exact_opposite_native_drive_and_same_preparation(self):
        old, new = positive.plan_rows('cold31'), negative.plan_rows()
        self.assertEqual(len(old), len(new))
        for a,b in zip(old,new):
            for key in ('time','axis','position','velocity','kp','kd'):
                self.assertEqual(a[key],b[key])
        self.assertEqual([int((r['torque']+10)*4095/20) for r in new], [2047,2050,2019,2019,2047])
        self.assertEqual(new[0],old[0])
        self.assertEqual(new[1],old[1])
        self.assertEqual(new[-1],old[-1])
        self.assertAlmostEqual(native_net(new[1]),0.,places=12)
        self.assertAlmostEqual(native_net(new[2]),-native_net(old[2]),places=12)
        self.assertAlmostEqual(native_net(new[2]),-.1514041514041514,places=12)
        wrong = dict(old[2],torque=-old[2]['torque'])
        self.assertGreater(abs(native_net(wrong)+native_net(old[2])),.02)
        self.assertEqual((negative.DURATION,negative.DRIVE_AFTER,negative.TRANSIT,negative.MAX_TRAVEL),(1.2,.3,.03,.20))

    def test_reject_other_directions_and_boolean_aliases(self):
        for direction in (True,False,1,0,2,-1.,None):
            with self.assertRaises(ValueError):
                negative.plan_rows(direction)


if __name__ == '__main__':
    unittest.main()
