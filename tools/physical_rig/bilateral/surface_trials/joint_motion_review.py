"""Independent saved-only compact-support calculation for a native witness.

This verifies reported-velocity support; it does not estimate true velocity
or authenticate sources. The containing parser must establish identity/time.
"""
import math


class CompactMotionReview:
    def __init__(self, start, direction):
        assert math.isfinite(start) and direction in (-1, 1)
        self.start, self.direction, self.history = start, direction, []

    def observe(self, receive, sequence, position, velocity):
        assert all(math.isfinite(x) for x in (receive, position, velocity)) and receive >= 0
        assert type(sequence) is int and sequence > 0
        value = (receive, sequence, position, velocity)
        if self.history:
            last = self.history[-1]
            if sequence == last[1]:
                assert value == last
                return
            assert sequence > last[1] and receive > last[0]
            if receive-last[0] >= .020:
                self.history = []
        self.history.append(value)
        self.history = self.history[-128:]
        while len(self.history) > 1 and self.history[1][0] < receive-.140:
            self.history.pop(0)

    def evidence(self, now):
        assert math.isfinite(now) and now >= self.start
        if not self.history:
            return dict(supported=False)
        last = self.history[-1]
        assert now >= last[0]
        positive = [v[0] >= self.start+.200 and self.direction*(v[3]+50/4095) >= 100/4095-1e-12
                    for v in self.history]
        consecutive = 0
        for value in reversed(positive):
            if not value:
                break
            consecutive += 1
        span = last[0]-self.history[-consecutive][0] if consecutive else 0.
        begin = last[0]-.100
        duration = sum(max(0., b[0]-max(a[0], begin)) for a, b, good
                       in zip(self.history, self.history[1:], positive) if good)
        complete = self.history[0][0] <= begin+1e-12
        occupied = duration/.100 if complete else 0.
        return dict(supported=complete and now-last[0] < .020 and occupied >= .90-1e-12 and
                    consecutive >= 3 and span >= .020-1e-12,
                    occupancy=occupied, positive_span=span, positive_samples=consecutive, age=now-last[0])
