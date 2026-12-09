"""Revisit the existing source/raw readers between bounded supervision work.

This changes callback service order only. It never rewrites an observation time,
receipt, target, deadline, or result, and never starts another observer.
"""
import time


class WithdrawalIngress:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.calls = 0
        self.last = None
        self.maximum_elapsed = 0.

    def service(self, proof, source, raw, interrupted):
        if interrupted() or proof is None or proof.failure is not None:
            return False
        start = self.clock()
        go = proof.plan_started
        # Once the original start binding exists, static TX matching needs
        # timely target ingestion too. Preserve the existing endpoint path
        # after26s; this service grants no START/ARM or motion authority.
        if go is None or start >= go+26.:
            return False
        self.calls += 1
        try:
            source()
            if not interrupted() and proof.failure is None:
                raw()
            return True
        finally:
            end = self.clock()
            self.last = dict(start=start, end=end)
            self.maximum_elapsed = max(self.maximum_elapsed, end-start)

    def report(self):
        return dict(calls=self.calls, last=self.last,
                    maximum_elapsed=self.maximum_elapsed,
                    scope='Existing bounded readers revisited; no new observation authority or deadline changes')
