import unittest
from balanced_torque_probe import design, integer_moments, STEP, CYCLES, PHASE_TICKS


class BalancedProbeTest(unittest.TestCase):
    def test_excitation_has_zero_commanded_impulse_and_first_moment(self):
        points = design()
        for length in PHASE_TICKS:
            part = [p for p in points if p.phase == f'excite_{length}']
            self.assertEqual(len(part), CYCLES * 4 * length)
            for start in range(0, len(part), 4 * length):
                self.assertEqual(integer_moments(part[start:start + 4 * length]), (0, 0))

    def test_protocol_floor_codec_recovers_every_selected_bin(self):
        for point in design():
            row = point.csv_row()
            self.assertEqual(row['axis'], 3)
            self.assertEqual((row['kp'], row['position'], row['velocity']), (0., 0., 0.))
            self.assertEqual(int((row['torque'] + 10) / 20 * 4095), point.torque_code)
            self.assertEqual(int(row['kd'] / 5 * 4095), point.damping_code)

    def test_brake_is_bounded_through_both_speed_boundaries(self):
        points = [p for p in design() if p.phase == 'brake']
        mean = sum(p.decoded()[1] - p.decoded()[0] * 50 / 4095 for p in points) / len(points)
        self.assertLess(abs(mean), 1e-5)
        for p in points:
            d, ff = p.decoded()
            for velocity in (-.5, .5):
                self.assertLess(abs(d * (-50 / 4095 - velocity) + ff), .21)

    def test_finite_schedule_and_zero_position_gain(self):
        points = design()
        self.assertEqual([p.tick for p in points], list(range(len(points))))
        self.assertEqual(len(points), 1248)
        self.assertEqual(len(points) * STEP, 2.496)
        self.assertEqual(points[-1].phase, 'brake')


if __name__ == '__main__':
    unittest.main()
