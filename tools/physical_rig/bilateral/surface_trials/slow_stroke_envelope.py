"""Passive exact-input envelope for the 26 s C328/D128/FF61 slow stroke.

No I/O or hardware admission. Timed plan identity, actual packet matching,
source ownership and full P+D+FF safety checks remain separate requirements.
"""
import math

from unloaded_slow_stroke import offset_code
from slow_stroke_feedforward import offset_code as ff_code, request as ff_request


class SlowStrokeEnvelope:
    def __init__(self, anchor):
        if type(anchor) is not int or not 0 <= anchor - 210 <= anchor + 367 <= 65535:
            raise ValueError('Native anchor must contain the complete stroke')
        self.anchor = anchor
        self._wire = frozenset(self.selected(i) for i in range(13001))
        self._targets = frozenset(self._target_tuple(i) for i in range(13001))

    def selected(self, index):
        return (self.anchor + offset_code(index), 2047, 328, 128,
                2047 + ff_code(index, 61))

    def _target_tuple(self, index):
        return ((self.anchor + offset_code(index) + .5) * 25 / 65535 - 12.5,
                0., (328 + .5) * 500 / 4095, (128 + .5) * 5 / 4095,
                ff_request(index, 61))

    def target_at(self, index):
        return dict(mode=1, **dict(zip(('position', 'velocity', 'kp', 'kd', 'torque'),
                                      self._target_tuple(index))))

    def wire_allowed(self, codes, anchor):
        return (type(anchor) is int and anchor == self.anchor
                and isinstance(codes, (tuple, list)) and len(codes) == 5
                and all(type(v) is int for v in codes)
                and tuple(codes) in self._wire)

    def target_allowed(self, target, anchor):
        try:
            keys = ('position', 'velocity', 'kp', 'kd', 'torque')
            return (type(anchor) is int and anchor == self.anchor
                    and type(target['mode']) is int and target['mode'] == 1
                    and all(type(target[k]) in (int, float)
                            and math.isfinite(target[k]) for k in keys)
                    and tuple(target[k] for k in keys) in self._targets)
        except (KeyError, TypeError, ValueError, OverflowError):
            return False

    def validate_plan(self, rows):
        if len(rows) != 13001:
            raise ValueError('Complete fixed 26 s grid required')
        for i, row in enumerate(rows):
            expected = self.target_at(i)
            if (float(row['time']) != i / 500 or float(row['axis']) != 3.
                    or any(float(row[k]) != expected[k]
                           for k in ('position', 'velocity', 'kp', 'kd', 'torque'))):
                raise ValueError('Exact slow stroke row mismatch')
        return dict(rows=13001, anchor=self.anchor, P_code=328, D_code=128,
                    FF_amplitude_codes=61, hardware_admission=False)
