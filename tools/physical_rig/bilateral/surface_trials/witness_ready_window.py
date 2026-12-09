"""Require a continuous fresh startup interval before a completion witness is READY."""


class WitnessReadyWindow:
    HOLD_NS = 250_000_000
    FRESH_NS = 20_000_000
    STATUS_NS = 2_000_000_000
    DEADLINE_NS = 8_000_000_000

    def __init__(self, boot_ns):
        self._stamp(boot_ns)
        self.boot_ns = boot_ns
        self.last_poll_ns = self.stable_since_ns = self.ready_ns = None
        self.last_count = self.polls = self.resets = self.max_poll_gap_ns = 0

    @staticmethod
    def _stamp(value):
        if type(value) is not int or not 0 <= value < 1 << 63:
            raise ValueError('Nonnegative integer host clock required')

    def observe(self, now_ns, count, last_completion_ns, status_ns):
        self._stamp(now_ns)
        if type(count) is not int or count < self.last_count or count < 0:
            raise ValueError('Completion count regressed or is invalid')
        if now_ns < self.boot_ns or (self.last_poll_ns is not None and now_ns < self.last_poll_ns):
            raise ValueError('Startup clock regressed')
        for stamp in (last_completion_ns, status_ns):
            if stamp is not None:
                self._stamp(stamp)
                if stamp > now_ns:
                    raise ValueError('Future startup evidence')
        if self.ready_ns is not None:
            return True
        if now_ns >= self.boot_ns + self.DEADLINE_NS:
            raise TimeoutError('Original witness READY deadline exceeded')
        gap = 0 if self.last_poll_ns is None else now_ns - self.last_poll_ns
        self.max_poll_gap_ns = max(self.max_poll_gap_ns, gap)
        self.last_poll_ns, self.last_count = now_ns, count
        self.polls += 1
        healthy = (count >= 30 and last_completion_ns is not None and status_ns is not None
                   and now_ns-last_completion_ns < self.FRESH_NS
                   and now_ns-status_ns < self.STATUS_NS)
        if not healthy or gap >= self.FRESH_NS:
            if self.stable_since_ns is not None:
                self.resets += 1
            self.stable_since_ns = None
        if healthy:
            if self.stable_since_ns is None:
                self.stable_since_ns = now_ns
            if now_ns-self.stable_since_ns >= self.HOLD_NS:
                self.ready_ns = now_ns
        return self.ready_ns is not None

    def report(self):
        return dict(boot_ns=self.boot_ns, required_stable_ns=self.HOLD_NS,
                    freshness_ns=self.FRESH_NS, ready_deadline_ns=self.boot_ns+self.DEADLINE_NS,
                    stable_since_ns=self.stable_since_ns, ready_ns=self.ready_ns,
                    last_poll_ns=self.last_poll_ns, polls=self.polls, resets=self.resets,
                    max_poll_gap_ns=self.max_poll_gap_ns)
