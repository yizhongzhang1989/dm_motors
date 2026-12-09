"""Broker lease renewed by the actual bilateral parent/monitor progress loop.

No timer or background thread: a blocked or dead process cannot keep its lease
alive. The broker owns the 20ms deadline and never rearms an expired session.
"""
import re
import time


class PumpHeartbeat:
    PERIOD_NS = 5_000_000

    def __init__(self, node, bus, epoch, role, *, clock=time.monotonic_ns, message_type=None):
        if (role not in ('owner', 'monitor') or type(epoch) is not int
                or not 0 < epoch < 2**64
                or not (bus == '/can/main' or re.fullmatch(r'/dwell_relative_private418_\d+_\d+_\d+/can', bus))):
            raise ValueError('Explicit broker namespace, uint64 epoch and independent role required')
        if message_type is None:
            from std_msgs.msg import UInt64MultiArray
            message_type = UInt64MultiArray
        self.publisher = node.create_publisher(message_type, bus+'/supervision_'+role, 1)
        self.message_type = message_type
        self.epoch, self.role, self.clock = epoch, role, clock
        self.sequence = 0
        self.last_sent_ns = 0
        self.last_seen_ns = 0
        self.closed = False

    def pulse(self):
        if self.closed:
            return False
        now = self.clock()
        if type(now) is not int or now <= 0 or now < self.last_seen_ns:
            raise ValueError('Finite monotonic nanosecond clock required')
        self.last_seen_ns = now
        if self.sequence and now-self.last_sent_ns < self.PERIOD_NS:
            return False
        if self.sequence >= 2**64-1:
            raise OverflowError('Heartbeat sequence exhausted')
        sequence = self.sequence+1
        self.publisher.publish(self.message_type(data=[self.epoch, sequence, now]))
        self.sequence, self.last_sent_ns = sequence, now
        return True

    def close(self):
        self.closed = True

    def report(self):
        return dict(role=self.role, epoch=self.epoch, sequence=self.sequence,
                    last_sent_ns=self.last_sent_ns, period_ns=self.PERIOD_NS,
                    same_progress_loop=True, closed=self.closed)
