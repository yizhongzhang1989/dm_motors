"""Pace ordinary monitor iterations, without changing message/control predicates.

No catch-up iterations or accumulated sleep debt. The caller disables pacing
around source withdrawal and during STOP/signals. Requested sleep is not a hard
OS scheduling guarantee; actual duration and lateness are recorded separately.
"""
import time


class LoopPacer:
    PERIOD_NS = 1000000

    def __init__(self, clock=time.monotonic_ns, sleep=time.sleep):
        self.clock, self.sleep = clock, sleep
        self.begun = None
        self.iterations = self.waits = self.bypassed = self.overruns = 0
        self.requested_ns = self.waited_ns = self.maximum_wait_ns = 0
        self.maximum_lateness_ns = 0
        self.longest = None

    def begin(self):
        self.begun = self.clock()
        self.iterations += 1

    def finish(self, allowed):
        if type(allowed) is not bool or self.begun is None:
            raise ValueError('Begin iteration and provide explicit pacing permission')
        now = self.clock()
        if now < self.begun:
            raise ValueError('Monotonic clock regression')
        due = self.begun + self.PERIOD_NS
        self.begun = None
        if not allowed:
            self.bypassed += 1
            return False
        remaining = due-now
        if remaining <= 0:
            self.overruns += 1
            self.maximum_lateness_ns = max(self.maximum_lateness_ns, -remaining)
            return False
        self.sleep(remaining * 1e-9)
        finished = self.clock()
        if finished < now:
            raise ValueError('Monotonic clock regression')
        elapsed = finished-now
        self.waits += 1
        self.requested_ns += remaining
        self.waited_ns += elapsed
        self.maximum_lateness_ns = max(self.maximum_lateness_ns, max(0,finished-due))
        if elapsed > self.maximum_wait_ns:
            self.maximum_wait_ns = elapsed
            self.longest = dict(begun_ns=now,requested_ns=remaining,elapsed_ns=elapsed)
        return True

    def report(self):
        return dict(period_ns=self.PERIOD_NS,iterations=self.iterations,waits=self.waits,
                    bypassed=self.bypassed,overruns=self.overruns,
                    requested_ns=self.requested_ns,waited_ns=self.waited_ns,
                    maximum_wait_ns=self.maximum_wait_ns,
                    maximum_lateness_ns=self.maximum_lateness_ns,longest=self.longest)
