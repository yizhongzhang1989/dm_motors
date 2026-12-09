"""One-use, whole-recording integrity barrier before physical enable.

No samples are discarded and no counters are restarted. This is an additional
recording prerequisite; the independent observers retain every motion guard.
"""
import math


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class RecordingArm:
    def __init__(self):
        self.requested = None
        self.ack = None
        self.rejection = None
        self.feedback = {}
        self.states = {}

    def observe(self, kind, row):
        if kind in ('feedback', 'state'):
            (self.feedback if kind == 'feedback' else self.states)[str(row['axis'])] = dict(row)

    def request(self, sent, now):
        if self.requested is not None or not finite(sent) or not finite(now) or not 0 <= now-sent < .2:
            raise ValueError('Invalid or repeated recording qualification request')
        self.requested = sent

    def ready(self, evidence, extra_issues, now):
        """Discovery must drain reliable startup history before reporting READY."""
        # Discovery readiness is not permission to enable: historical gaps are
        # rejected explicitly by the subsequent one-use qualification request.
        if not finite(now) or extra_issues:
            return False
        for axis in ('1', '2', '3'):
            fb, state = self.feedback.get(axis), self.states.get(axis)
            if fb is None or state is None:
                return False
            if fb['target_active'] or state['phase'] != 0 or state['status'] != 0 or state['target_active']:
                return False
            clock = fb['receive_time']
            if not finite(clock) or not 0 <= now-clock < .020 or not 0 <= now-state['host_time'] < .020:
                return False
            record = evidence.feedback.get(axis)
            if record is None:return False
            counter, span = record['counter']['feedback_count'], record['receive_time']['steady']
            if counter['count'] < 100 or span['last']-span['first'] < .200:
                return False
        return True

    def poll(self, evidence, extra_issues, now):
        if self.requested is None or self.ack is not None or self.rejection is not None:
            return None
        issues = evidence.quality() + list(extra_issues)
        if issues:
            raise ValueError('Recording is not continuous before enable: ' + repr(issues))
        if not finite(now) or not 0 <= now-self.requested < .2:
            raise ValueError('Recording qualification fixed200ms deadline')
        axes = {}
        for axis in ('1', '2', '3'):
            fb, state = self.feedback.get(axis), self.states.get(axis)
            if fb is None or state is None:
                return None
            if fb['target_active'] or state['phase'] != 0 or state['status'] != 0 or state['target_active']:
                raise ValueError('Recording qualification requires all axes disabled')
            clock = fb['receive_time']
            if not finite(clock) or clock > now:
                raise ValueError('Invalid recording feedback clock')
            if clock < self.requested or now-clock >= .020 or state['host_time'] < self.requested:
                return None
            record = evidence.feedback[axis]
            counter = record['counter']['feedback_count']
            span = record['receive_time']['steady']
            if counter['count'] < 100 or span['last']-span['first'] < .200:
                return None
            axes[axis] = dict(first_count=counter['first'], last_count=counter['last'], count=counter['count'],
                              first_acquired=span['first'], last_acquired=clock)
        self.ack = dict(type='ARM_RECORDING_QUALIFIED', request_sent=self.requested,
                        qualified_at=now, axes=axes, whole_recording_continuous=True)
        validate_ack(self.ack, self.requested, now)
        return self.ack


def validate_ack(ack, sent, now):
    if not isinstance(ack, dict) or ack.get('type') != 'ARM_RECORDING_QUALIFIED' or \
            ack.get('request_sent') != sent or ack.get('whole_recording_continuous') is not True:
        raise ValueError('Recording qualification identity mismatch')
    at = ack.get('qualified_at')
    if not all(finite(v) for v in (sent, at, now)) or not sent <= at <= now or now-sent >= .2 or now-at >= .02:
        raise ValueError('Recording qualification receipt expired')
    if set(ack.get('axes', {})) != {'1', '2', '3'}:
        raise ValueError('Recording qualification missing an axis')
    for row in ack['axes'].values():
        first, last, count = (row.get(k) for k in ('first_count', 'last_count', 'count'))
        lo, hi = row.get('first_acquired'), row.get('last_acquired')
        if not all(type(v) is int for v in (first, last, count)) or first <= 0 or count < 100 or last-first+1 != count:
            raise ValueError('Recording qualification counter gap/reset')
        if not finite(lo) or not finite(hi) or hi-lo < .2 or not sent <= hi <= at or now-hi >= .02:
            raise ValueError('Recording qualification acquisition coverage')
    return True
