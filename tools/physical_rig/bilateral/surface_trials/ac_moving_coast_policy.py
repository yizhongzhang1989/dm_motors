"""Pure bounded causal motion predicate; no motor, ROS or process operations.

This ports the selected C++ model predicate. A caller still owns raw/typed
matching, native80 freshness, source/owner guards and immediate fault stopping.
It is not by itself permission to enable hardware or a release qualification.
"""
from collections import deque
from dataclasses import dataclass

MS = 1_000_000
FIRST_ELAPSED = 23_400 * MS
LAST_ELAPSED = 25_446 * MS
HISTORY_NS = 120 * MS
CAPACITY = 256


def integer(value, name):
    if type(value) is not int:
        raise ValueError(name + ' must be an integer')
    return value


@dataclass(frozen=True, slots=True)
class Sample:
    acquired: int
    delivered: int
    position: int
    status: int


@dataclass(frozen=True, slots=True)
class Evidence:
    directed_bins: tuple = ((0, 0), (0, 0))
    counts: tuple = ((0, 0), (0, 0))
    fresh: bool = False
    moving: bool = False


@dataclass(frozen=True, slots=True)
class Decision:
    kind: int = 0  # 0 none, 1 moving witness, 2 latest-clock fallback
    at: int = -1
    evidence: Evidence = Evidence()


class Policy:
    def __init__(self, go):
        if integer(go, 'go') < 0:
            raise ValueError('Negative start')
        self.go = go
        self.history = {1: deque(), 3: deque()}
        self.last_acquired = {}
        self.last_delivered = {}
        self.last_observed = -1
        self.last_decision = -1
        self.decision = Decision()

    def observe(self, axis, sample, now):
        integer(axis, 'axis'); integer(now, 'now')
        if type(sample) is not Sample:
            raise ValueError('Selected immutable sample required')
        for name in ('acquired', 'delivered', 'position', 'status'):
            integer(getattr(sample, name), name)
        if (axis not in self.history or sample.acquired < 0 or
                sample.delivered < sample.acquired or now < sample.delivered or
                not 0 <= sample.position <= 65535 or sample.status not in (0, 1)):
            raise ValueError('Invalid causal compact observation')
        # Additional defensive bounds reject invalid caller histories. They do
        # not change the predicate for the selected chronological 500 Hz data.
        if now < max(self.last_observed, self.last_decision):
            raise ValueError('Observation callback clock went backwards')
        if (axis in self.last_acquired and
                (sample.acquired <= self.last_acquired[axis] or
                 sample.delivered < self.last_delivered[axis])):
            raise ValueError('Repeated or reordered compact observation')
        q = self.history[axis]
        q.append(sample)
        while q and q[0].acquired < now - HISTORY_NS:
            q.popleft()
        if len(q) > CAPACITY:
            raise ValueError('Motion history capacity exceeded')
        self.last_acquired[axis] = sample.acquired
        self.last_delivered[axis] = sample.delivered
        self.last_observed = now

    def evidence(self, now):
        integer(now, 'now')
        bins, counts = [[0, 0], [0, 0]], [[0, 0], [0, 0]]
        all_fresh = all_moving = True
        for a, axis, direction in ((0, 1, 1), (1, 3, -1)):
            q = self.history[axis]
            if (not q or q[-1].delivered > now or q[-1].acquired > now or
                    now - q[-1].acquired >= 20 * MS or q[-1].status != 1):
                all_fresh = all_moving = False
                continue
            for w, length, required in ((0, 20 * MS, 1), (1, 100 * MS, 4)):
                first = last = None
                continuous = True
                for sample in q:
                    if not now-length <= sample.acquired <= now or sample.delivered > now:
                        continue
                    if sample.status != 1 or (last and sample.acquired-last.acquired >= 20*MS):
                        continuous = False
                    if first is None:
                        first = sample
                    last = sample
                    counts[a][w] += 1
                if first is not None:
                    bins[a][w] = direction * (last.position-first.position)
                if not continuous or counts[a][w] < 2 or bins[a][w] < required:
                    all_moving = False
        return Evidence(tuple(map(tuple, bins)), tuple(map(tuple, counts)), all_fresh, all_moving)

    def decide(self, now, healthy):
        integer(now, 'now')
        if type(healthy) is not bool:
            raise ValueError('Explicit healthy boolean required')
        if now < max(self.last_decision, self.last_observed):
            raise ValueError('Decision clock went backwards')
        self.last_decision = now
        if self.decision.kind:
            return self.decision
        if not healthy or now < self.go + FIRST_ELAPSED:
            return Decision()
        e = self.evidence(now)
        if not e.fresh:
            return Decision()  # Caller must execute its existing fault stop.
        if now > self.go + LAST_ELAPSED:
            raise ValueError('Missed latest decision')
        if e.moving or now == self.go + LAST_ELAPSED:
            self.decision = Decision(1 if e.moving else 2, now, e)
        return self.decision
