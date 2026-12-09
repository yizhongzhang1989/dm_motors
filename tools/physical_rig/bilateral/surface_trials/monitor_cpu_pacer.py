"""Reserve CPU headroom for a finite real-time monitor's ordinary iterations.

The kernel may suspend an always-runnable RT thread when its per-second budget
is exhausted. Aim for80% thread CPU use while retaining the existing1ms cycle
floor. Withdrawal/STOP bypass all waits. A requested wait is capped at1ms;
neither this helper nor its clocks replace any safety deadline.
"""
import time


class LoopPacer:
    PERIOD_NS = 1_000_000
    MAX_WAIT_NS = 1_000_000

    def __init__(self, clock=time.monotonic_ns, sleep=time.sleep,
                 cpu=time.thread_time_ns):
        self.clock, self.sleep, self.cpu = clock, sleep, cpu
        self.begun = self.cpu_begun = None
        self.iterations = self.waits = self.bypassed = self.overruns = 0
        self.cpu_budget_waits = self.capped_waits = 0
        self.requested_ns = self.waited_ns = self.maximum_wait_ns = 0
        self.maximum_lateness_ns = self.ordinary_cpu_ns = 0
        self.longest = None
        self.previous_begin = None
        self.maximum_begin_gap_ns = 0

    def begin(self):
        now, cpu = self.clock(), self.cpu()
        if self.previous_begin is not None:
            self.maximum_begin_gap_ns = max(self.maximum_begin_gap_ns,
                                           now-self.previous_begin)
        self.previous_begin = now
        self.begun, self.cpu_begun = now, cpu
        self.iterations += 1

    def finish(self, allowed):
        if type(allowed) is not bool or self.begun is None:
            raise ValueError('Begin iteration and provide explicit pacing permission')
        now, cpu = self.clock(), self.cpu()
        if now < self.begun or cpu < self.cpu_begun:
            raise ValueError('Clock regression')
        used = cpu-self.cpu_begun
        period_due = self.begun+self.PERIOD_NS
        # Integer ceil(used/.8), avoiding a floating-point deadline.
        cpu_due = self.begun+(used*5+3)//4
        self.begun = self.cpu_begun = None
        if not allowed:
            self.bypassed += 1
            return False
        self.ordinary_cpu_ns += used
        due = max(period_due, cpu_due)
        needed = due-now
        if now >= period_due:
            self.overruns += 1
        if needed <= 0:
            self.maximum_lateness_ns = max(self.maximum_lateness_ns, -needed)
            return False
        self.cpu_budget_waits += cpu_due > period_due
        self.capped_waits += needed > self.MAX_WAIT_NS
        requested = min(needed, self.MAX_WAIT_NS)
        self.sleep(requested*1e-9)
        finished = self.clock()
        if finished < now:
            raise ValueError('Clock regression')
        elapsed = finished-now
        self.waits += 1
        self.requested_ns += requested
        self.waited_ns += elapsed
        self.maximum_lateness_ns = max(self.maximum_lateness_ns,
                                       max(0, finished-(now+requested)))
        if elapsed > self.maximum_wait_ns:
            self.maximum_wait_ns = elapsed
            self.longest = dict(begun_ns=now, requested_ns=requested,
                                elapsed_ns=elapsed)
        return True

    def report(self):
        return dict(period_ns=self.PERIOD_NS, maximum_requested_wait_ns=self.MAX_WAIT_NS,
                    target_cpu_fraction=.8, iterations=self.iterations,
                    waits=self.waits, bypassed=self.bypassed, overruns=self.overruns,
                    cpu_budget_waits=self.cpu_budget_waits, capped_waits=self.capped_waits,
                    ordinary_cpu_ns=self.ordinary_cpu_ns,
                    requested_ns=self.requested_ns, waited_ns=self.waited_ns,
                    maximum_wait_ns=self.maximum_wait_ns,
                    maximum_lateness_ns=self.maximum_lateness_ns,
                    maximum_begin_gap_ns=self.maximum_begin_gap_ns, longest=self.longest)
