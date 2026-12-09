"""Bounded causal polling adapter for the selected moving-coast predicate.

Pure preparation only: no ROS, motor I/O or hardware admission. The caller must
offer independently validated raw/typed matches at their actual availability
time, keep all current source/native/physical guards, and issue FD immediately
on a decision or any exception. A returned deadline is never renewable.
"""
from collections import deque
from dataclasses import dataclass

from ac_moving_coast_policy import (
    Policy, Sample, Decision, MS, FIRST_ELAPSED, LAST_ELAPSED, HISTORY_NS,
    CAPACITY, integer,
)

PERIOD = 2 * MS
ISSUANCE_WINDOW = 4 * MS


@dataclass(frozen=True, slots=True)
class ScheduledDecision:
    decision: Decision
    observed_at: int
    latest_issue: int


class Schedule:
    def __init__(self, go, phase=0):
        integer(phase, 'phase')
        if phase not in (0, MS):
            raise ValueError('Selected model poll phase required')
        self.policy = Policy(go)
        self.next_tick = go + FIRST_ELAPSED + phase
        self.latest_tick = go + LAST_ELAPSED
        self.pending = deque()
        self.last_acquired = {}
        self.wall = -1
        self.result = None
        self.failure = None
        self.evaluations = 0

    def _require(self, condition, reason):
        if not condition:
            self.failure = self.failure or reason
            raise ValueError(self.failure)

    def _clock(self, now):
        self._require(self.failure is None, self.failure)
        self._require(type(now) is int and now >= max(0, self.wall),
                      'Scheduler callback clock went backwards or is invalid')
        self.wall = now

    def offer(self, axis, sample, now):
        self._clock(now)
        self._require(self.result is None, 'Observation after stop decision')
        self._require(type(axis) is int and axis in (1, 3) and
                      type(sample) is Sample, 'Invalid matched observation')
        self._require(all(type(getattr(sample, k)) is int for k in
                          ('acquired', 'delivered', 'position', 'status')) and
                      0 <= sample.acquired <= sample.delivered == now and
                      0 <= sample.position <= 65535 and sample.status in (0, 1),
                      'Observation must use actual match availability clock')
        self._require(axis not in self.last_acquired or
                      sample.acquired > self.last_acquired[axis],
                      'Matched observation acquisition replay/regression')
        self.last_acquired[axis] = sample.acquired
        # Before the first decision retain only the same 120 ms horizon as the
        # predicate. Once a tick is due, never prune data it could have used.
        horizon = min(now, self.next_tick) - HISTORY_NS
        self.pending = deque((a, s) for a, s in self.pending
                             if s.acquired >= horizon)
        if sample.acquired >= horizon:
            self.pending.append((axis, sample))
        self._require(len(self.pending) <= 2 * CAPACITY,
                      'Pending motion observation capacity exceeded')

    def poll(self, now, healthy):
        self._clock(now)
        self._require(type(healthy) is bool and healthy,
                      'Current independent proof is not healthy')
        if self.result is not None:
            self._require(now <= self.result.latest_issue,
                          'Stop decision issuance deadline missed')
            return self.result
        self._require(now <= self.next_tick + ISSUANCE_WINDOW,
                      'Fixed decision tick service deadline missed')
        while self.next_tick <= now:
            tick = self.next_tick
            while self.pending and self.pending[0][1].delivered <= tick:
                axis, sample = self.pending.popleft()
                try:
                    self.policy.observe(axis, sample, tick)
                except ValueError as error:
                    self._require(False, str(error))
            try:
                decision = self.policy.decide(tick, True)
            except ValueError as error:
                self._require(False, str(error))
            self.evaluations += 1
            self._require(self.policy.evidence(tick).fresh,
                          'No fresh matched feedback at fixed decision tick')
            if decision.kind:
                self.result = ScheduledDecision(decision, now,
                                                tick + ISSUANCE_WINDOW)
                return self.result
            self._require(tick < self.latest_tick,
                          'Latest decision failed to produce stop')
            # Phase 1 ms still includes the exact common latest deadline.
            self.next_tick = min(tick + PERIOD, self.latest_tick)
        return None

    def check_issue(self, now):
        self._clock(now)
        self._require(self.result is not None and
                      self.result.observed_at <= now <= self.result.latest_issue,
                      'Stop issuance outside original decision window')
        return self.result
