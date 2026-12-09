"""Finite A-only probe policy with a mechanically coupled, disabled C motor.

No ROS or device I/O. C feedback is required, but a C target cannot be obtained
from this interface. The caller must enforce C's disabled state independently
and execute/confirm STOP when this policy ends or its source disappears.
"""
from dataclasses import dataclass

from isolated_reference_policy import Policy as ReferencePolicy
from isolated_reference_request import parameters


@dataclass(frozen=True)
class Point:
    phase: str
    reason: str
    a_codes: tuple | None

    def codes(self, axis):
        if type(axis) is not int or axis != 1 or self.a_codes is None:
            raise ValueError('Only a live A-axis target is available')
        return self.a_codes

    def parameters(self, axis):
        return parameters(axis, self.codes(axis))


class Policy:
    def __init__(self, start_ns, plan, baseline):
        # Reuse the validated schedule, feedback timestamps, native-code checks,
        # and six-mrad /0.1rad/s reserve. The paired hold is never published.
        self.reference = ReferencePolicy(start_ns, plan, baseline)

    @property
    def failed(self):
        return self.reference.failed

    @property
    def finished(self):
        return self.reference.finished

    def step(self, tick, now_ns, feedback):
        point = self.reference.step(tick, now_ns, feedback)
        if point.phase == 'hold':
            self.reference.finished = True
            return Point('done', 'plan_complete' if point.reason == 'nominal'
                         else 'source_reserve', None)
        if point.phase not in ('settle', 'ramp'):
            self.reference.failed = True
            raise ValueError('Unexpected passive-C policy phase')
        return Point(point.phase, '', point.codes(1))
