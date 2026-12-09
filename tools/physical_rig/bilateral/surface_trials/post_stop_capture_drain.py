"""Bounded nonblocking takes from existing aggregate RX/TX/submission subscriptions.

No additional DDS readers and no new proof deadline. Callbacks retain their
original acquisition timestamps, validation and failure behavior.
"""
import time


class CaptureDrain:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.entries = []
        self.cursor = 0
        self.calls = self.callbacks = self.takes = 0
        self.max_elapsed = 0.

    def add(self, subscription, callback):
        if any(s is subscription for s, _ in self.entries):
            raise ValueError('Duplicate priority subscription')
        if len(self.entries) >= 3:
            raise ValueError('Only existing RX/TX/submission subscriptions')
        self.entries.append((subscription, callback))

    def drain(self, active):
        if not active:
            return 0
        if len(self.entries) != 3:
            raise ValueError('All three aggregate capture subscriptions required')
        begin = self.clock()
        idle = delivered = 0
        self.calls += 1
        try:
            for _ in range(12):
                sub, callback = self.entries[self.cursor]
                self.cursor = (self.cursor+1) % len(self.entries)
                with sub.handle:
                    message = sub.handle.take_message(sub.msg_type, sub.raw)
                self.takes += 1
                if message is None:
                    idle += 1
                else:
                    idle = 0
                    callback(message[0])
                    delivered += 1
                    self.callbacks += 1
                if idle >= len(self.entries) or self.clock()-begin >= .0004:
                    break
        finally:
            self.max_elapsed = max(self.max_elapsed, self.clock()-begin)
        return delivered

    def report(self):
        return dict(calls=self.calls, callbacks=self.callbacks, takes=self.takes,
                    max_elapsed_s=self.max_elapsed, take_budget=12,
                    requested_time_budget_s=.0004, additional_readers=0)
