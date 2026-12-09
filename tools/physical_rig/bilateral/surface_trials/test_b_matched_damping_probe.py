"""Check matched native drive and reduced damping in actual quantized space."""
import unittest
import b_low_speed_hysteresis_probe as original
import b_matched_damping_probe as candidate


def decoded(row):
    kd_code = int(row['kd'] * 4095 / 5)
    ff_code = int((row['torque'] + 10) * 4095 / 20)
    kd = kd_code * 5 / 4095
    velocity = int((row['velocity'] + 50) * 4095 / 100) * 100 / 4095 - 50
    ff = ff_code * 20 / 4095 - 10
    return kd_code, ff_code, kd, kd * velocity + ff


class TestMatchedDamping(unittest.TestCase):
    def test_native_net_drive_and_bias_match(self):
        old = original.plan_rows('cold31')
        new = candidate.plan_rows()
        self.assertEqual(len(old), len(new))
        for a, b in zip(old, new):
            for key in ('time', 'axis', 'position', 'velocity', 'kp'):
                self.assertEqual(a[key], b[key])
        self.assertEqual([decoded(row)[:2] for row in new],
                         [(491,2047), (491,2049), (491,2080), (491,2080), (491,2047)])
        self.assertAlmostEqual(decoded(new[2])[2], .5995115995115995)
        self.assertLess(abs(decoded(new[2])[3] - decoded(old[2])[3]), .000006)
        self.assertLess(abs(decoded(new[1])[3]), .000006)
        # Matching is at zero speed; viscous opposition must actually decrease.
        old_moving = decoded(old[2])[3] - decoded(old[2])[2] * .1
        new_moving = decoded(new[2])[3] - decoded(new[2])[2] * .1
        self.assertGreater(new_moving - old_moving, .040)
        self.assertEqual(new[-1]['torque'], 0.)
        self.assertEqual(candidate.DURATION, original.DURATION)
        self.assertEqual(candidate.MAX_TRAVEL, original.MAX_TRAVEL)

    def test_returned_rows_do_not_retain_mutations(self):
        rows = candidate.plan_rows()
        rows[2]['torque'] = 1.
        self.assertEqual(decoded(candidate.plan_rows()[2])[:2], (491,2080))


if __name__ == '__main__':
    unittest.main()
