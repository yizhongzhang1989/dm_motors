"""Independent raw-feedback decision and outcome; no ROS or motor authority."""
from collections import deque
from dataclasses import asdict

from b_first_motion_guard import FirstMotionGuard


class MotionDecision:
    # The retained mechanical scan includes host delivery delays through8ms.
    # Longer delivery is a rejected observation, followed by the outer STOP.
    maximum_delivery_ns = 8_000_000

    def __init__(self):
        self.guard = FirstMotionGuard()
        self.fc_ns = None
        self.start_ns = None
        self.first_force_ns = None
        self.pending = deque()
        self.anchor_packet = None

    @staticmethod
    def fresh(received, observed):
        if not (type(received) is int and type(observed) is int and received > 0
                and 0 <= observed - received <= MotionDecision.maximum_delivery_ns):
            raise ValueError('Motion observation delivery exceeds8ms')

    def fc(self, sent_ns, observed_ns):
        self.fresh(sent_ns, observed_ns)
        if self.fc_ns is not None:
            raise ValueError('Repeated FC')
        self.fc_ns = sent_ns
        return self.drain(observed_ns)

    def feedback(self, can_id, data, received_ns, observed_ns):
        self.fresh(received_ns, observed_ns)
        FirstMotionGuard._decode(can_id, data, received_ns, observed_ns)
        if len(self.pending) >= 64:
            raise ValueError('Unbound enabled feedback queue')
        self.pending.append((can_id, bytes(data), received_ns))
        return self.drain(observed_ns)

    def drain(self, observed_ns):
        if self.fc_ns is None:
            return self.guard.stop
        while self.pending:
            can_id, data, received = self.pending.popleft()
            self.fresh(received, observed_ns)
            if received <= self.fc_ns:
                raise ValueError('Enabled B feedback precedes selected FC')
            if self.guard.anchor is None:
                self.anchor_packet = dict(can_id=can_id, data=data.hex(),
                                          received_ns=received, observed_ns=observed_ns,
                                          fc_ns=self.fc_ns)
                self.guard.bind_enable_reply(can_id, data, received, observed_ns)
            else:
                self.guard.observe(can_id, data, received, observed_ns)
        return self.guard.stop

    def start(self, started_ns):
        if self.start_ns is not None or self.fc_ns is None or started_ns <= self.fc_ns:
            raise ValueError('Unbound or repeated motion START')
        self.start_ns = started_ns

    def force(self, sent_ns):
        if self.start_ns is None or sent_ns < self.start_ns + 196_000_000:
            raise ValueError('Ramp force before declared phase')
        if self.first_force_ns is None:
            self.first_force_ns = sent_ns

    def outcome(self, fence_ns, expected_end_ns):
        stop = self.guard.stop
        if stop is not None:
            # Startup or balanced-input noise trips stop safely but do not
            # qualify a test of the ramp. No true-motion claim is made here.
            if (self.start_ns is not None and self.first_force_ns is not None
                    and stop.received_ns >= self.first_force_ns
                    and fence_ns is not None and expected_end_ns is not None
                    and fence_ns < expected_end_ns):
                return 'motion_guard_stop'
            return 'pre_ramp_abort'
        if (self.start_ns is not None and fence_ns is not None
                and expected_end_ns is not None and fence_ns >= expected_end_ns):
            return 'finite_no_trigger'
        return 'unqualified_stop'

    def report(self):
        return dict(fc_ns=self.fc_ns, start_ns=self.start_ns,
                    first_force_ns=self.first_force_ns, anchor_packet=self.anchor_packet,
                    pending=len(self.pending),
                    stop=None if self.guard.stop is None else asdict(self.guard.stop),
                    maximum_delivery_ns=self.maximum_delivery_ns,
                    physical_motion_proved=False)
