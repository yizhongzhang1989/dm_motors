"""Independent fixed26 clock binding; no claim of motion or surface contact."""
import copy
import math


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class ReleaseBinding:
    def __init__(self, go_time, face):
        if not finite(go_time) or go_time < 0 or face != 'unloaded':
            raise ValueError('Fixed26 binding requires valid START and unloaded protocol')
        self.go_time = go_time
        self.event_time = self.plan_end = go_time + 26.
        self.verified = dict(protocol='unloaded_fixed26_v1', started=go_time,
                             endpoint=self.event_time, motion_witness=False)
        self.first_transition = self.failure = None
        self.last_clock = go_time

    def fail(self, message):
        self.failure = self.failure or message
        raise ValueError(self.failure)

    def tick(self, now):
        if self.failure:
            raise ValueError(self.failure)
        if not finite(now) or now < self.last_clock:
            self.fail('Invalid fixed26 binding clock')
        self.last_clock = now
        if now > self.event_time + .004 and self.first_transition is None:
            self.fail('No source transition by fixed endpoint+4ms')
        return self.verified

    def transition(self, now):
        self.tick(now)
        if self.first_transition is None:
            if not self.event_time <= now <= self.event_time + .004:
                self.fail('First source transition outside fixed endpoint+4ms')
            self.first_transition = now

    def propose(self, event, now):
        self.fail('External release proposal forbidden for fixed26 input')

    def report(self):
        return copy.deepcopy(dict(verified=self.verified, first_transition=self.first_transition,
                                  failure=self.failure, event_time=self.event_time,
                                  protocol='unloaded_fixed26_v1'))
