"""Finite, pure A/C reference policy; no ROS, device I/O, or hardware admission.

The caller supplies decoded compact feedback and owns the independent guardian,
source-expiry STOP, native torque checks, output81 recording, and disabled tail.
Holding a position reference with nonzero P does not imply zero applied torque.
"""
from dataclasses import dataclass
import math

from isolated_reference_request import parameters

STEP_NS = 2_000_000
HOLD_NS = 500_000_000
POSITION_STEP = 25. / 65535.


@dataclass(frozen=True)
class Point:
    phase: str
    reason: str
    a_codes: tuple | None
    c_codes: tuple | None

    def codes(self, axis):
        if self.phase == 'done' or type(axis) is not int or axis not in (1, 3):
            raise ValueError('A live A/C target is required')
        return self.a_codes if axis == 1 else self.c_codes

    def parameters(self, axis):
        return parameters(axis, self.codes(axis))


class Policy:
    """One 500 Hz plan, six-mrad reserve, then a 500 ms position hold."""

    def __init__(self, start_ns, plan, baseline):
        if type(start_ns) is not int or start_ns <= 0 or len(plan) != 2451:
            raise ValueError('Positive start timestamp and 2451-row plan required')
        if set(baseline) != {1, 3} or not all(math.isfinite(x) for x in baseline.values()):
            raise ValueError('Finite A/C decoded entry positions required')
        self.plan = tuple((tuple(row[1]), tuple(row[3])) for row in plan)
        for pair in self.plan:
            parameters(1, pair[0])
            parameters(3, pair[1])
        self.baseline = dict(baseline)
        self.start_ns = start_ns
        self.next_tick = 0
        self.previous_ns = None
        self.hold_ns = None
        self.anchors = None
        self.reason = ''
        self.finished = False
        self.failed = False

    def step(self, tick, now_ns, feedback):
        try:
            return self._step(tick, now_ns, feedback)
        except Exception:
            self.failed = True
            raise

    def _step(self, tick, now_ns, feedback):
        if self.failed or self.finished:
            raise ValueError('Policy already ended or failed')
        if type(tick) is not int or tick != self.next_tick or not 0 <= tick <= 2451:
            raise ValueError('Finite consecutive source ticks required')
        due = self.start_ns + tick * STEP_NS
        if type(now_ns) is not int or not due <= now_ns <= due + 1_000_000:
            raise ValueError('Source absolute schedule violation')
        if self.previous_ns is not None and not 0 < now_ns-self.previous_ns <= 4_000_000:
            raise ValueError('Source publication gap')
        if set(feedback) != {1, 3}:
            raise ValueError('Both compact feedback samples required')
        for sample in feedback.values():
            code, received = sample['p_code'], sample['received_ns']
            if (type(code) is not int or not 0 <= code <= 65535
                    or type(received) is not int or not 0 < received <= now_ns
                    or now_ns-received > 20_000_000
                    or not math.isfinite(sample['p']) or not math.isfinite(sample['v'])
                    or abs(sample['p']-(-12.5+code*25./65535.)) > 1e-12):
                raise ValueError('Invalid or stale compact feedback')
        self.next_tick += 1
        self.previous_ns = now_ns
        if self.hold_ns is None:
            velocity = any(abs(v['v']) > .1 for v in feedback.values())
            travel = any(abs(feedback[a]['p']-self.baseline[a]) >= .006 for a in (1, 3))
            if tick >= 2200 or velocity or travel:
                self.hold_ns = now_ns
                self.reason = 'nominal' if tick >= 2200 else ('velocity_reserve' if velocity else 'travel_reserve')
                self.anchors = (tuple(pair[0] for pair in self.plan[-1]) if tick >= 2200
                                else tuple(feedback[a]['p_code'] for a in (1, 3)))
        if self.hold_ns is not None:
            if now_ns-self.hold_ns >= HOLD_NS:
                self.finished = True
                return Point('done', self.reason, None, None)
            pair = tuple((p, 2047+tick % 2, 66, 41, 2048-tick % 2) for p in self.anchors)
            return Point('hold', self.reason, *pair)
        return Point('settle' if tick < 100 else 'ramp', '', *self.plan[tick])
