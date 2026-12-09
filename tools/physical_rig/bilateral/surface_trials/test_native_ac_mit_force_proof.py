import copy
import struct
import unittest
from native_ac_mit_force_proof import MitForceProof
from native_a_damping_proof import FC, FD, ZERO
import native_mit_force_plan as plan


def feedback(axis, status=0, pc=60000, vc=2048, tc=2048, temperature=30):
    return bytes((axis | status << 4, pc >> 8, pc & 255, vc >> 4,
                  ((vc & 15) << 4) | (tc >> 8), tc & 255, temperature, temperature))


def message(source, sequence, target, at):
    ns = round(at * 1e9)
    return dict(client_id=source, token='', request_id=0, sequence=sequence,
                valid_for=.03, hold_until_lease_expiry=False, target=target,
                header=dict(stamp=dict(sec=ns // 10**9, nanosec=ns % 10**9)))


class JointMitTest(unittest.TestCase):
    def frame(self, p, kind, axis, data, at):
        p.frame(kind, axis, data, round(at * 1e9), at + .0001)

    def raw(self, p, at, active=(1, 3)):
        for axis in (1, 2, 3):
            self.frame(p, 'RX', 0, feedback(axis, int(axis in active)), at + axis * 1e-9)

    def a_source(self, p, seq, at):
        p.a_source(message('joint', seq, p.a.target, at), at + .0001, round((at + .0001) * 1e9))

    def ready(self, c=True):
        p = MitForceProof('joint')
        self.raw(p, 1., ())
        p.arm(1.004, 11.2)
        p.watching = True
        self.frame(p, 'TX', 1, ZERO, 1.0045)
        self.frame(p, 'TX', 1, FC, 1.005)
        self.a_source(p, 1, 1.006)
        self.frame(p, 'TX', 1, p.a.wire, 1.007)
        self.raw(p, 1.008, (1,))
        if c:
            p.arm_c(1.009)
            self.frame(p, 'TX', 3, ZERO, 1.011)
            self.frame(p, 'TX', 3, FC, 1.012)
            self.raw(p, 1.013)
            p.begin_force(plan.definition(1.017, 'joint'), 1.014)
        return p

    def run_normal(self, p, stop_ms=11958, drop_a_ms=None, drop_c_seq=None):
        for ms in range(1014, stop_ms + 1):
            at = ms / 1000.
            if ms >= 1016 and (ms - 1006) % 10 == 0 and ms < 6956:
                if drop_a_ms is None or ms < drop_a_ms:
                    self.a_source(p, (ms - 1006) // 10 + 1, at)
            if 1017 <= ms <= 1937 and (ms - 1017) % 10 == 0:
                seq = (ms - 1017) // 10 + 1
                if drop_c_seq is None or seq < drop_c_seq:
                    p.c_source(message('joint', seq, plan.target(seq), at),
                               at + .0001, round((at + .0001) * 1e9))
            if ms % 2 == 1 and ms < 6956:
                self.frame(p, 'TX', 1, p.a.wire, at)
            if 1018 <= ms < 1953 and ms % 2 == 0:
                seq = min(plan.COUNT, (ms - 1017) // 10 + 1)
                self.frame(p, 'TX', 3, plan.wire(seq), at)
            if ms == 1952:
                p.seal_c(at + .0002, normal=True)
            if ms == 1953:
                self.frame(p, 'TX', 3, FD, at)
            if ms == 6956:
                p.seal_a(at, normal=True)
                self.frame(p, 'TX', 1, FD, at + .0002)
            if ms == 6958:
                p.begin_tail(at)
            if ms % 2 == 0:
                self.raw(p, at, (1, 3) if ms < 1954 else ((1,) if ms < 6958 else ()))
            p.tick(at + .0001)
        return stop_ms / 1000. + .0002

    def test_complete_raw_joint_lifecycle_and_five_second_tails(self):
        p = self.ready()
        now = self.run_normal(p, stop_ms=11960)
        self.assertGreaterEqual(p.c.wire_count, 400)
        self.assertEqual(p.c.last_sequence, 93)
        self.assertTrue(p.completed(now)['protocol_completed'])
        self.assertFalse(p.completed(now)['actual_moving_withdrawal_proven'])
        self.assertEqual(p.mode_writes, [])
        self.assertIsNone(p.task_id)
        self.assertEqual(p.a.damping, 3)
        self.assertEqual(p.c.damping, 5)

    def test_C_activation_requires_A_wire_source_feedback_and_separate_arm(self):
        p = self.ready(c=False)
        with self.assertRaisesRegex(RuntimeError, 'C activation'):
            self.frame(p, 'TX', 3, FC, 1.010)
        for field, value in [('first_damping_ns', None), ('last_source', None), ('fd_ns', 1008000000)]:
            p = self.ready(c=False)
            setattr(p.a, field, value)
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                p.arm_c(1.009)
        p = self.ready(c=False)
        p.a.latest['status'] = 0
        with self.assertRaises(RuntimeError):
            p.arm_c(1.009)

    def test_new_mode_does_not_inherit_mode4_task_deadline(self):
        p = self.ready()
        self.run_normal(p, stop_ms=1300)
        self.assertIsNone(p.task_id)
        self.assertIsNone(p.c.fd_ns)

    def test_source_loss_on_either_axis_requires_explicit_stop(self):
        for loss in ('A', 'C'):
            p = self.ready()
            with self.subTest(loss=loss), self.assertRaisesRegex(RuntimeError, 'explicit STOP'):
                self.run_normal(p, stop_ms=1300,
                                drop_a_ms=1106 if loss == 'A' else None,
                                drop_c_seq=10 if loss == 'C' else None)
            self.assertIsNone(p.c.fd_ns)
            self.assertIsNone(p.a.fd_ns)
            # A failed observer must request STOP; TTL alone is never closure.
            now = max(p.latest[a]['ns'] for a in (1, 2, 3)) * 1e-9 + .001
            p.emergency_stop(now, loss + ' source missing')
            self.frame(p, 'TX', 3, FD, now + .001)
            self.frame(p, 'TX', 1, FD, now + .002)
            self.raw(p, now + .003, ())
            self.assertIsNotNone(p.a.off_ns)
            self.assertIsNotNone(p.c.off_ns)
            with self.assertRaises(RuntimeError):
                p.completed(now + .004)

    def test_B_enable_physical_limits_and_feedback_gap_still_fail(self):
        cases = [feedback(2, 1), feedback(3, 1, pc=60040), feedback(3, 1, vc=2053),
                 feedback(3, 1, tc=2300), feedback(3, 1, temperature=48)]
        for b in cases:
            p = self.ready()
            with self.subTest(data=b.hex()), self.assertRaises(RuntimeError):
                self.frame(p, 'RX', 0, b, 1.014)
        p = self.ready()
        with self.assertRaisesRegex(RuntimeError, 'gap'):
            self.raw(p, 1.034)

    def test_no_RAM_mode_Flash_zero_task_or_B_target_path(self):
        p = self.ready()
        for can_id, b in [(2, FC), (2, ZERO), (0x303, FC), (0x303, FD),
                          (2047, bytes([3, 0, 85, 10, 4, 0, 0, 0])),
                          (2047, bytes([3, 0, 85, 25, 0, 0, 0, 0])),
                          (2047, bytes([3, 0, 170, 0, 0, 0, 0, 0]))]:
            with self.subTest(can_id=can_id, data=b.hex()), self.assertRaises(RuntimeError):
                self.frame(p, 'TX', can_id, b, 1.014)
        for call in (p.begin_maintenance, p.accept_task, p.configure_integral_comparison,
                     p.configure_velocity_comparison):
            with self.assertRaises(RuntimeError):
                call()
        with self.assertRaisesRegex(RuntimeError, 'mode differs'):
            self.frame(p, 'RX', 0, bytes([3, 0, 51, 10]) + struct.pack('<I', 4), 1.014)

    def test_early_normal_stop_cannot_short_circuit_protocol_or_recovery(self):
        p = self.ready()
        with self.assertRaises(RuntimeError):
            p.seal_c(1.020, normal=True)
        with self.assertRaises(RuntimeError):
            p.seal_a(1.020, normal=True)
        with self.assertRaisesRegex(RuntimeError, 'early A STOP'):
            self.frame(p, 'TX', 1, FD, 1.021)

    def test_stop_before_arm_is_available_but_never_proves_activation(self):
        p = MitForceProof('joint')
        for axis in (1, 2, 3):
            self.frame(p, 'TX', axis, FD, 1.)
        self.assertIsNone(p.a.fc_ns)
        self.assertIsNone(p.c.fc_ns)
        with self.assertRaises(RuntimeError):
            p.completed(1.001)


if __name__ == '__main__':
    unittest.main()
