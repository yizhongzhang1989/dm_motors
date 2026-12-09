"""Pure joint MIT protocol proof. No ROS, device access, or hardware admission.

A supplies its existing D3 stream; C applies the fixed D5 signed force plan.
B remains disabled. Every stop is explicit; source expiry alone is insufficient.
The caller must latch failures and STOP both motors. Mechanical qualification
and independent process supervision are separate prerequisites.
"""
import struct
from native_mode4_move_proof import MoveProof, require
from native_a_damping_proof import DampingProof, FC, FD
from native_c_mit_force_proof import CForceProof
import native_mit_force_plan as plan


class MitForceProof(MoveProof):
    def __init__(self, source):
        super().__init__()
        self.a = DampingProof(source, 3)
        self.c = CForceProof(source)
        self.c_arm_at = None

    def arm(self, now, anchor):
        super().arm(now, anchor)
        self.a.arm(now)

    def arm_c(self, now):
        require(self.failure is None and self.c_arm_at is None
                and self.armed_at is not None and self.a.prepared(now)
                and self.fresh(now) and all(self.latest[i]['status'] == 0 for i in (2, 3)),
                'C arm requires confirmed A damping and fresh disabled BC')
        self.c.arm(now)
        self.c_arm_at = now

    def begin_force(self, definition, now):
        require(self.failure is None and self.a.fd_ns is None, 'Force plan after joint failure/STOP')
        self.c.begin(definition, now)

    def enabled_allowed(self, axis):
        return ((axis == 1 and self.armed_at is not None)
                or (axis == 3 and self.c_arm_at is not None))

    def a_source(self, msg, now, ros_now_ns):
        self.a.source_message(msg, now, ros_now_ns)

    def c_source(self, msg, now, ros_now_ns):
        self.c.source_message(msg, now, ros_now_ns)

    def seal_c(self, now, normal=False):
        if normal:
            require(self.failure is None and self.c.fc_ns is not None
                    and self.c.source_count == self.c.last_sequence == plan.COUNT
                    and self.c.complete_edges()
                    and plan.HOLD_SECONDS <= now - self.c.fc_ns * 1e-9 <= plan.STOP_DEADLINE,
                    'C normal STOP lacks complete fixed force plan')
        else:
            self.fail('Emergency joint STOP')
        if self.c.arm_at is not None:
            self.c.stop_fence(now, emergency=not normal)

    def a_tail_ready(self, now):
        return (self.failure is None and self.coff is not None
                and now - self.coff * 1e-9 >= 5. and self.fresh(now)
                and self.latest[1]['status'] == 1
                and self.latest[2]['status'] == self.latest[3]['status'] == 0
                and self.a.fd_ns is None and self.a.last_source is not None
                and 0 <= now - self.a.last_source <= .02
                and self.a.last_wire_ns is not None
                and 0 <= now - self.a.last_wire_ns * 1e-9 <= .02)

    def seal_a(self, now, normal=False):
        if normal:
            require(self.a_tail_ready(now), 'A STOP lacks five-second damped C-off tail')
            self.c.completed()
        else:
            self.fail('Emergency joint STOP')
        if self.a.arm_at is not None:
            self.a.stop_fence(now)

    def emergency_stop(self, now, reason):
        self.fail(reason)
        self.seal_c(now)
        self.seal_a(now)

    def frame(self, kind, can_id, data, ns, now):
        d = bytes(data)
        require(len(d) == 8 and ns > 0, 'Malformed CAN frame')
        if kind == 'TX' and can_id in (1, 3):
            motor = self.a if can_id == 1 else self.c
            if d == FD and motor.arm_at is None:
                return  # STOP remains available before any activation.
            if can_id == 3 and d != FD and self.c.fc_ns is None:
                require(self.c_arm_at is not None and self.a.prepared(now),
                        'C activation before independently confirmed A damping')
            motor.frame(d, ns, now)
            if can_id == 3:
                self.fc, self.fd, self.coff = self.c.fc_ns, self.c.fd_ns, self.c.off_ns
                self.enable_count = int(self.fc is not None)
            elif d == FD and self.a.fc_ns is not None and self.failure is None:
                require(self.coff is not None and ns - self.coff >= 5_000_000_000
                        and self.a.stop_at is not None, 'Unexpected/early A STOP')
            return
        if kind == 'TX':
            if can_id == 2 and d == FD:
                return
            require(can_id == 2047 and d[0] in (1, 2, 3) and d[1] == 0,
                    'MIT joint forbids other command modes and B output')
            require((d[2] == 204 and d[3:] == bytes(5))
                    or (d[2] == 51 and d[3] in (7, 9, 10, 16, 20, 21, 22, 23, 32, 80, 81)
                        and d[4:] == bytes(4)), 'MIT joint forbids RAM/zero/Flash writes')
            return
        require(kind == 'RX' and can_id == 0, 'Unexpected CAN receive route')
        register = d[0] in (1, 2, 3) and d[1] == 0 and d[2] in (51, 85)
        if register:
            require(d[2] == 51, 'Unexpected RAM write acknowledgment')
            if d[3] == 10:
                require(struct.unpack('<I', d[4:])[0] == 1, 'Observed mode differs from MIT')
        super().frame(kind, can_id, d, ns, now)
        if not register and d[0] & 15 in (1, 3):
            motor = self.a if d[0] & 15 == 1 else self.c
            if self.watching or 0 <= now - ns * 1e-9 < .02:
                motor.feedback(ns, d[0] >> 4, now)
            self.coff = self.c.off_ns

    def activation_deadlines(self, now):
        # Each motor has its own activation epoch; mode4 task timers do not apply.
        self.a.tick(now)
        self.c.tick(now)
        if self.armed_at is not None and self.c_arm_at is None and self.failure is None:
            require(now - self.armed_at <= .08, 'C arm missing within A preparation80ms')

    def completed(self, now):
        self.tick(now)
        require(self.failure is None and self.tail_span(now) >= 5.,
                'Joint completion requires five-second fresh ABC-off tail')
        self.c.completed()
        self.a.closed(now)
        require(self.a.fd_ns - self.coff >= 5_000_000_000,
                'A damping ended before C-off plus5s')
        return dict(protocol_completed=True, actual_moving_withdrawal_proven=False,
                    hardware_admission=False)

    def begin_maintenance(self, *args, **kwargs):
        raise RuntimeError('MIT force probe forbids mode/gain maintenance')

    def accept_task(self, *args, **kwargs):
        raise RuntimeError('MIT force probe forbids tasks/leases')

    def configure_velocity_comparison(self):
        raise RuntimeError('MIT force probe keeps original velocity bounds')

    def configure_integral_comparison(self):
        raise RuntimeError('MIT force probe does not change firmware gains')

    def summary(self):
        return dict(super().summary(), mit_force=True, c_arm_at=self.c_arm_at,
                    a_damping=self.a.summary(), c_force=self.c.summary(),
                    hardware_admission=False)
