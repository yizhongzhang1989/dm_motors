"""Finite emergency STOP retry schedule; never generates motion or enables."""
PERIOD_NS = 50_000_000
TIMEOUT_NS = 1_000_000_000
MAX_RETRIES = 19


class StopRecovery:
    def __init__(self, started):
        self._clock(started)
        self.started = self.last_poll = started
        self.deadline = started+TIMEOUT_NS
        self.next_retry = started+PERIOD_NS
        self.retries = 0
        self.done_at = None

    @staticmethod
    def _clock(now):
        if type(now) is not int or now <= 0:
            raise ValueError('Positive monotonic nanoseconds required')

    def poll(self, now, confirmed):
        self._clock(now)
        if type(confirmed) is not bool or now < self.last_poll or self.done_at is not None:
            raise ValueError('Invalid recovery state or clock')
        self.last_poll = now
        if now >= self.deadline:
            raise TimeoutError('Emergency STOP recovery deadline')
        if confirmed:
            self.done_at = now
            return 'done'
        if now >= self.next_retry and self.retries < MAX_RETRIES:
            self.retries += 1
            # A delayed reader never sends a burst to catch up missed retries.
            self.next_retry = now+PERIOD_NS
            return 'retry'
        return 'wait'

    def summary(self):
        return dict(started=self.started, deadline=self.deadline,
                    period_ns=PERIOD_NS, maximum_retries=MAX_RETRIES,
                    retries=self.retries, last_poll=self.last_poll,
                    done_at=self.done_at)
