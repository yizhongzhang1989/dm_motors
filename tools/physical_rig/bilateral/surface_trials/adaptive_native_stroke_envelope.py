"""Passive monitor envelope for the finite native-P adaptive amplitude source.

Keeps the original set of native positions, P/D/V values and exact base plan.
Only FF becomes continuous in [-.4,.4] before native floor quantization. This
is an envelope check, not a timed-plan or observer-computation proof; the
source trace audit must independently establish those for every publication.
"""
import math
from slow_stroke_takeup400 import Takeup400StrokeEnvelope


class AdaptiveNativeStrokeEnvelope(Takeup400StrokeEnvelope):
    maximum = .4
    minimum_ff_code = int((-maximum + 10) / 20 * 4095)
    maximum_ff_code = int((maximum + 10) / 20 * 4095)

    def selected(self, index):
        # The repository's historical base class has P328/D128. Reuse only
        # its position/velocity/FF waveform, never its historical gains.
        position, velocity, _, _, ff = super().selected(index)
        return position, velocity, 164, 327, ff

    def _target_tuple(self, index):
        position, velocity, _, _, ff = super()._target_tuple(index)
        return position, velocity, (164+.5)*500/4095, (327+.5)*5/4095, ff

    def validate_plan(self, rows):
        result = super().validate_plan(rows)
        return dict(result, P_code=164, D_code=327)

    def __init__(self, anchor):
        super().__init__(anchor)
        self._wire_fixed = frozenset(values[:4] for values in self._wire)
        self._targets_fixed = frozenset(values[:4] for values in self._targets)

    def wire_allowed(self, codes, anchor):
        return (type(anchor) is int and anchor == self.anchor
                and isinstance(codes, (tuple, list)) and len(codes) == 5
                and all(type(value) is int for value in codes)
                and tuple(codes[:4]) in self._wire_fixed
                and self.minimum_ff_code <= codes[4] <= self.maximum_ff_code)

    def target_allowed(self, target, anchor):
        try:
            keys = ('position', 'velocity', 'kp', 'kd', 'torque')
            return (type(anchor) is int and anchor == self.anchor
                    and type(target['mode']) is int and target['mode'] == 1
                    and all(type(target[key]) in (int, float) and math.isfinite(target[key]) for key in keys)
                    and tuple(target[key] for key in keys[:4]) in self._targets_fixed
                    and abs(target['torque']) <= self.maximum)
        except (KeyError, TypeError, ValueError, OverflowError):
            return False
