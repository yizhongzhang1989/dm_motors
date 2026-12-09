"""Short cooperative pause after a monitor iteration delivered no input.

This does not discard messages, change executors or interpret control evidence.
The caller supplies counters for every polled input lane and disallows waiting
once STOP or a signal is pending. Actual OS sleep may exceed its request; record
that duration rather than claiming a hard scheduling bound.
"""
import time


class IdlePause:
    def __init__(self, clock=time.monotonic_ns, sleep=time.sleep):
        self.clock, self.sleep = clock, sleep
        self.request_seconds = .0001
        self.iterations = self.pauses = self.requested_ns = self.elapsed_ns = 0
        self.maximum_ns = 0
        self.longest = None

    def step(self, before, after, allowed):
        if type(allowed) is not bool or type(before) is not tuple or type(after) is not tuple:
            raise ValueError('Explicit permission and input counter tuples required')
        if len(before) != 7 or len(after) != 7 or any(type(v) is not int or v < 0 for v in before + after):
            raise ValueError('Seven nonnegative input counters required')
        if any(a < b for b, a in zip(before, after)):
            raise ValueError('Input counter regression')
        self.iterations += 1
        if not allowed or before != after:
            return False
        begun = self.clock()
        self.sleep(self.request_seconds)
        elapsed = self.clock() - begun
        if elapsed < 0:
            raise ValueError('Monotonic clock regression')
        self.pauses += 1
        self.requested_ns += 100000
        self.elapsed_ns += elapsed
        if elapsed > self.maximum_ns:
            self.maximum_ns = elapsed
            self.longest = dict(started_ns=begun, elapsed_ns=elapsed)
        return True

    def report(self):
        return dict(iterations=self.iterations, pauses=self.pauses,
                    requested_ns=self.requested_ns, elapsed_ns=self.elapsed_ns,
                    maximum_ns=self.maximum_ns, longest=self.longest,
                    request_seconds=self.request_seconds,
                    scope='Pause only on unchanged input counters before/after a complete loop; '
                          'no hard OS scheduling bound or device timing claim.')
