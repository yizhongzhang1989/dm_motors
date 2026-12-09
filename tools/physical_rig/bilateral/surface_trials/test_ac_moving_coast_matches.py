import copy
import unittest

from ac_moving_coast_policy import MS
from ac_moving_coast_matches import Matches

IDENTITIES = {a: dict(master_id=0, direction=1., pmax=12.5, vmax=50., tmax=10.)
              for a in (1, 3)}


def pair(axis=1, stamp=100*MS, count=10, p=48000, v=2047, t=2047):
    frame = dict(can_id=0, received_steady=stamp, length=8, fd=False,
                 error=False, extended=False, rtr=False,
                 data=[16+axis, p >> 8, p & 255, v >> 4,
                       ((v & 15) << 4)+(t >> 8), t & 255, 23, 22])
    row = dict(motor_id=axis, absolute_position_valid=True,
               feedback_count=count, receive_time=stamp*1e-9,
               native_position=-12.5+p*25/65535, velocity=-50+v*100/4095,
               torque=-10+t*20/4095, mos_temperature=23, rotor_temperature=22)
    return frame, row


class MatchTests(unittest.TestCase):
    def test_both_arrival_orders_use_second_callback(self):
        for raw_first in (True, False):
            with self.subTest(raw_first=raw_first):
                m = Matches(IDENTITIES, 0); f, row = pair()
                first = lambda now: m.compact(f, now)
                second = lambda now: m.feedback(1, row, now)
                if not raw_first: first, second = second, first
                self.assertEqual(first(101*MS), [])
                [(axis, sample)] = second(102*MS)
                self.assertEqual((axis, sample.acquired, sample.delivered,
                                  sample.position, sample.status),
                                 (1, 100*MS, 102*MS, 48000, 1))

    def test_batch_preserves_each_acquisition_and_axis(self):
        m = Matches(IDENTITIES, 0)
        pairs = [(a, *pair(a, (100+i*2)*MS, 10+i, 48000+i))
                 for i in range(3) for a in (1, 3)]
        for a, f, row in pairs: self.assertEqual(m.compact(f, 105*MS), [])
        result = []
        for a, f, row in pairs: result += m.feedback(a, row, 106*MS)
        self.assertEqual(len(result), 6)
        self.assertEqual(m.matched, {1: 3, 3: 3})
        self.assertEqual([s.position for a, s in result], [48000,48000,48001,48001,48002,48002])

    def test_payload_mutations_fail(self):
        for field in ('native_position', 'velocity', 'torque',
                      'mos_temperature', 'rotor_temperature'):
            with self.subTest(field=field):
                m = Matches(IDENTITIES, 0); f, row = pair(); row[field] += .01
                m.compact(f, 101*MS)
                with self.assertRaisesRegex(ValueError, 'payload mismatch'):
                    m.feedback(1, row, 102*MS)

    def test_lost_acquisition_not_skipped(self):
        m = Matches(IDENTITIES, 0); f, _ = pair(); _, row = pair(stamp=102*MS)
        m.compact(f, 103*MS)
        with self.assertRaisesRegex(ValueError, 'acquisition gap'):
            m.feedback(1, row, 104*MS)

    def test_typed_count_gap_not_skipped(self):
        m = Matches(IDENTITIES, 0); f, row = pair()
        m.compact(f, 101*MS); m.feedback(1, row, 102*MS)
        _, row = pair(stamp=104*MS, count=12)
        with self.assertRaisesRegex(ValueError, 'count gap'):
            m.feedback(1, row, 105*MS)

    def test_unmatched_expires_without_new_feedback(self):
        m = Matches(IDENTITIES, 0); f, _ = pair(); m.compact(f, 101*MS)
        m.expire(120*MS-1)
        with self.assertRaisesRegex(ValueError, 'expired20ms'):
            m.expire(120*MS)

    def test_delayed_second_half_cannot_restore_expired_pair(self):
        m = Matches(IDENTITIES, 0); f, row = pair(); m.compact(f, 101*MS)
        with self.assertRaisesRegex(ValueError, 'freshness20ms'):
            m.feedback(1, row, 120*MS)

    def test_replay_rejected_after_match_consumed(self):
        m = Matches(IDENTITIES, 0); f, row = pair()
        m.compact(f, 101*MS); m.feedback(1, row, 102*MS)
        with self.assertRaisesRegex(ValueError, 'duplicate/regression'):
            m.compact(f, 103*MS)

    def test_status_and_frame_flags_rejected(self):
        for field in ('fd', 'error', 'extended', 'rtr', 'status'):
            with self.subTest(field=field):
                m = Matches(IDENTITIES, 0); f, _ = pair()
                if field == 'status': f['data'][0] = 1
                else: f[field] = True
                with self.assertRaises(ValueError): m.compact(f, 101*MS)

    def test_native_register_and_B_do_not_supply_motion(self):
        m = Matches(IDENTITIES, 0); f, row = pair(axis=2)
        self.assertEqual(m.compact(f, 101*MS), [])
        self.assertEqual(m.feedback(2, row, 102*MS), [])
        f, _ = pair(); f['data'][1:3] = [0, 0x55]
        self.assertEqual(m.compact(f, 103*MS), [])
        self.assertEqual(m.matched, {1:0,3:0})

    def test_pre_horizon_disabled_input_ignored(self):
        m = Matches(IDENTITIES, 101*MS); f, row = pair(); f['data'][0] = 1
        self.assertEqual(m.compact(f, 102*MS), [])
        self.assertEqual(m.feedback(1, row, 103*MS), [])

    def test_timestamp_float_rounding_within_one_nanosecond(self):
        # Source MotorFeedback stores seconds as double, raw stores uint64 ns.
        stamp = 3332607000123456
        m = Matches(IDENTITIES, 0); f, row = pair(stamp=stamp)
        m.compact(f, stamp+MS)
        [(a, s)] = m.feedback(1, row, stamp+2*MS)
        self.assertEqual(s.acquired, stamp)

    def test_full_queue_faults_instead_of_dropping(self):
        m = Matches(IDENTITIES, 0)
        with self.assertRaisesRegex(ValueError, 'capacity'):
            for i in range(65):
                f, _ = pair(stamp=100*MS+i)
                m.compact(f, 101*MS)

    def test_clock_fault_latches(self):
        m = Matches(IDENTITIES, 0); m.expire(100)
        with self.assertRaisesRegex(ValueError, 'clock'): m.expire(99)
        with self.assertRaisesRegex(ValueError, 'clock'): m.expire(101)

    def test_identity_change_rejected(self):
        for key in ('direction', 'pmax', 'vmax', 'tmax'):
            identities = copy.deepcopy(IDENTITIES); identities[1][key] *= -1
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'identity'):
                Matches(identities, 0)


if __name__ == '__main__':
    unittest.main()
