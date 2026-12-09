"""Finite renewal after a fault, only while actual ABC disabled proof is fresh.

Before disabled proof arrives this sends nothing and leaves the existing broker
20 ms deadline running. It has no thread, timer, motor sender, or rearm path.
"""
import math


class FaultDisabledHeartbeat:
    TIMEOUT = .020
    MAXIMUM = 5.

    def __init__(self):
        self.terminal = self.deadline = self.first_verified = None
        self.last_now = None
        self.calls = self.renewals = self.waits = 0
        self.closed_reason = None

    def close(self, heartbeat, reason):
        self.closed_reason = self.closed_reason or reason
        heartbeat.close()
        return False

    def tick(self, heartbeat, off, now, *, terminal, deadline, disabled):
        self.calls += 1
        if self.closed_reason or heartbeat.closed:
            return self.close(heartbeat, 'Already closed; never rearm')
        if (not all(isinstance(v, (int, float)) and math.isfinite(v)
                    for v in (now, terminal, deadline))
                or now < terminal or deadline <= now
                or self.last_now is not None and now < self.last_now):
            return self.close(heartbeat, 'Invalid or expired finite fault interval')
        self.last_now = now
        if self.terminal is None:
            self.terminal = terminal
            self.deadline = min(deadline, terminal + self.MAXIMUM)
        if terminal != self.terminal or now >= self.deadline:
            return self.close(heartbeat, 'Fault interval changed or expired')
        self.deadline = min(self.deadline, deadline)
        if (not heartbeat.last_sent_ns or
                not 0 <= now - heartbeat.last_sent_ns * 1e-9 < self.TIMEOUT):
            return self.close(heartbeat, 'Original broker heartbeat interval expired')
        if off.failure is not None or off.sealed_at is not None:
            return self.close(heartbeat, 'Disabled proof failed or already sealed')
        good = (disabled and off.fence == terminal and off.all_matched()
                and off.raw_fresh_off(now) and set(off.axes) == {1, 2, 3}
                and all(row['fd'] is not None and row['fd'] >= terminal
                        and row['latest_matched'] is not None
                        and row['latest_matched']['receive_time'] > row['fd']
                        and row['latest_matched']['feedback_count'] > off.final_counts.get(axis, -1)
                        and 0 <= now - row['latest_matched']['receive_time'] < self.TIMEOUT
                        and row['latest_matched']['target_active'] is False
                        for axis, row in off.axes.items()))
        if not good:
            if self.first_verified is not None:
                return self.close(heartbeat, 'Established disabled evidence lost')
            self.waits += 1
            return False
        if self.first_verified is None:
            self.first_verified = now
        renewed = heartbeat.pulse()
        self.renewals += int(renewed)
        return renewed

    def report(self):
        return dict(terminal=self.terminal, deadline=self.deadline,
                    first_verified=self.first_verified, calls=self.calls,
                    renewals=self.renewals, waits=self.waits,
                    closed_reason=self.closed_reason,
                    scope='Faulted session remains failed; renew only fresh disabled ABC evidence')
