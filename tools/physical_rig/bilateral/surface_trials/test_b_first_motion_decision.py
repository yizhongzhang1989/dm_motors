import unittest

from b_first_motion_decision import MotionDecision
from b_first_motion_profile import plan_rows, torque_code, code_at, codes_between


def packet(position=8392, velocity=2047):
    return bytes([0x12, position >> 8, position & 255, velocity >> 4,
                  ((velocity & 15) << 4) | 7, 255, 23, 22])


def armed():
    d = MotionDecision()
    d.fc(1_000_000_000, 1_001_000_000)
    d.feedback(0, packet(), 1_002_000_000, 1_003_000_000)
    d.start(1_010_000_000)
    return d


class MotionDecisionTests(unittest.TestCase):
    def test_exact_model_plan_and_quantization(self):
        rows = plan_rows()
        self.assertEqual(len(rows), 64)
        self.assertEqual([torque_code(r['torque']) for r in rows],
                         [2047, 2050, *range(2051, 2112), 2047])
        self.assertTrue(all(r['axis'] == 2 and r['kp'] == r['position'] == r['velocity'] == 0
                            and int(r['kd'] * 4095 / 5) == 819 for r in rows))
        self.assertEqual([r['time'] for r in rows[2:-1]], [.200 + i * .016 for i in range(61)])
        self.assertEqual(code_at(.199), 2050)
        self.assertEqual(code_at(.200), 2051)
        self.assertEqual(code_at(1.199), 2111)
        self.assertEqual(code_at(1.2), 2047)
        self.assertNotIn(2052, codes_between(.198, .204))

    def test_rx_callback_before_tx_callback_keeps_first_causal_anchor(self):
        d = MotionDecision()
        d.feedback(0, packet(), 1_002_000_000, 1_003_000_000)
        self.assertIsNone(d.guard.anchor)
        d.fc(1_000_000_000, 1_004_000_000)
        self.assertEqual(d.anchor_packet['received_ns'], 1_002_000_000)
        self.assertEqual(d.guard.anchor, 8392)

    def test_position_and_velocity_stop_after_ramp(self):
        for data, reason in ((packet(8396), 'position_guard'),
                             (packet(8392, 2051), 'velocity_guard'),
                             (packet(8396, 2051), 'position_guard')):
            d = armed()
            d.force(1_211_000_000)
            d.feedback(0, data, 1_212_000_000, 1_213_000_000)
            self.assertEqual(d.guard.stop.reason, reason)
            self.assertEqual(d.outcome(1_213_000_000, 2_210_000_000), 'motion_guard_stop')
            self.assertFalse(d.report()['physical_motion_proved'])

    def test_early_noise_is_abort_not_ramp_qualification(self):
        d = armed()
        d.feedback(0, packet(8392, 2051), 1_012_000_000, 1_013_000_000)
        self.assertEqual(d.outcome(1_013_000_000, 2_210_000_000), 'pre_ramp_abort')
        d.force(1_211_000_000)
        self.assertEqual(d.outcome(1_013_000_000, 2_210_000_000), 'pre_ramp_abort')

    def test_no_trigger_and_unexplained_early_stop_are_distinct(self):
        d = armed()
        self.assertEqual(d.outcome(1_213_000_000, 2_210_000_000), 'unqualified_stop')
        self.assertEqual(d.outcome(2_210_000_000, 2_210_000_000), 'finite_no_trigger')

    def test_lineage_replays_stale_frames_and_unbound_force_rejected(self):
        d = MotionDecision()
        d.feedback(0, packet(), 999_000_000, 1_001_000_000)
        with self.assertRaisesRegex(ValueError, 'precedes'):
            d.fc(1_000_000_000, 1_002_000_000)
        d = armed()
        with self.assertRaises(ValueError):
            d.fc(1_004_000_000, 1_005_000_000)
        with self.assertRaises(ValueError):
            d.feedback(0, packet(), 1_002_000_000, 1_006_000_000)
        with self.assertRaisesRegex(ValueError, '8ms'):
            armed().feedback(0, packet(), 1_011_000_000, 1_019_000_001)
        with self.assertRaises(ValueError):
            MotionDecision().force(1_211_000_000)
        with self.assertRaises(ValueError):
            armed().force(1_205_000_000)


if __name__ == '__main__':
    unittest.main()
