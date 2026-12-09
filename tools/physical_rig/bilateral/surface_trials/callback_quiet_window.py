"""Disabled AB startup quiet evidence collected from every delivered callback.

This passive prerequisite cannot enable a motor. Identity, raw continuity,
recording freshness and the controller's own startup gate remain independent.
Both axes need five consecutive feedback counts, eight milliseconds of source
coverage and eight milliseconds of observed quiet. Latest feedback and state
must each remain younger than ten milliseconds and within 0.04 rad/s.
"""
import math


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class CallbackQuietWindow:
    def __init__(self):
        self.feedback_rows = {}
        self.state_rows = {}
        self.quiet_since = None
        self.samples = {1: 0, 2: 0}
        self.first_acquired = {}
        self.last_clock = None
        self.resets = 0
        self.last_reset = None

    def _reset(self, reason):
        if self.quiet_since is not None:
            self.resets += 1
        self.quiet_since = None
        self.samples = {1: 0, 2: 0}
        self.first_acquired = {}
        self.last_reset = reason

    @staticmethod
    def _axis(axis):
        if type(axis) is not int or axis not in (1, 2):
            raise ValueError('AB axis 1 or 2 required')

    def _clock(self, now):
        if not _finite(now) or (self.last_clock is not None and now < self.last_clock):
            self._reset('invalid or backwards observation clock')
            return False
        self.last_clock = now
        return True

    @staticmethod
    def _quiet(row, now, state=False):
        return (row is not None and _finite(row['acquired']) and
                0 <= now-row['acquired'] < .010 and
                _finite(row['velocity']) and abs(row['velocity']) <= .04 and
                row['target_active'] is False and
                (not state or (type(row['phase']) is int and row['phase'] == 0 and
                               type(row['status']) is int and row['status'] == 0)) and
                (state or (type(row['count']) is int and row['count'] > 0)))

    def _update(self, now, new_axis=None):
        if not self._clock(now):
            return False
        if not all(self._quiet(self.feedback_rows.get(a), now) and
                   self._quiet(self.state_rows.get(a), now, True) for a in (1, 2)):
            self._reset('missing, stale, moving or enabled observation')
            return False
        if self.quiet_since is None:
            self.quiet_since = now
            self.samples = {1: 1, 2: 1}
            self.first_acquired = {a: self.feedback_rows[a]['acquired'] for a in (1, 2)}
        elif new_axis is not None:
            self.samples[new_axis] += 1
        return True

    def feedback(self, axis, count, acquired, velocity, target_active, now):
        self._axis(axis)
        previous = self.feedback_rows.get(axis)
        self.feedback_rows[axis] = dict(count=count, acquired=acquired,
                                       velocity=velocity, target_active=target_active)
        if previous is not None and not (
                type(count) is int and type(previous['count']) is int and
                count == previous['count']+1 and _finite(acquired) and
                _finite(previous['acquired']) and acquired > previous['acquired']):
            self._reset('feedback counter gap/replay or non-increasing acquisition clock')
        self._update(now, axis)

    def state(self, axis, phase, status, target_active, acquired, velocity, now):
        self._axis(axis)
        previous = self.state_rows.get(axis)
        self.state_rows[axis] = dict(phase=phase, status=status,
                                    target_active=target_active, acquired=acquired,
                                    velocity=velocity)
        if previous is not None and (not _finite(acquired) or
                not _finite(previous['acquired']) or acquired < previous['acquired']):
            self._reset('backwards state acquisition clock')
        self._update(now)

    def ready(self, now):
        if not self._update(now):
            return False
        return (now-self.quiet_since >= .008 and all(
            self.samples[a] >= 5 and
            self.feedback_rows[a]['acquired']-self.first_acquired[a] >= .008
            for a in (1, 2)))

    def snapshot(self):
        return dict(quiet_since=self.quiet_since, samples=dict(self.samples),
                    first_acquired=dict(self.first_acquired),
                    last_acquired={a: r['acquired'] for a, r in self.feedback_rows.items()},
                    resets=self.resets, last_reset=self.last_reset)
