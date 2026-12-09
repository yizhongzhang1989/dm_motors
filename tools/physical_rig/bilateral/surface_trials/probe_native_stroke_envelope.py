"""Bounds for the explicitly selected finite C position-loop diagnostic.

The base plan remains exactly P164/D327/V2047. Published P0 targets require
the separate phase guard; neither guard proves the source's received-motion
permission. The independent source/snapshot audit establishes that computation.
Physical speed, travel, full native effort and withdrawal guards remain separate.
"""
import math
from adaptive_native_stroke_envelope import AdaptiveNativeStrokeEnvelope


class ProbeNativeStrokeEnvelope(AdaptiveNativeStrokeEnvelope):
    def __init__(self, anchor):
        super().__init__(anchor)
        self._probe_wire = frozenset((p, v, 0, d) for p, v, _, d in self._wire_fixed)
        self._probe_targets = frozenset((p, v, 0., d) for p, v, _, d in self._targets_fixed)

    def wire_allowed(self, codes, anchor):
        return (super().wire_allowed(codes, anchor) or
                (type(anchor) is int and anchor == self.anchor
                 and isinstance(codes, (tuple, list)) and len(codes) == 5
                 and all(type(value) is int for value in codes)
                 and tuple(codes[:4]) in self._probe_wire
                 and self.minimum_ff_code <= codes[4] <= self.maximum_ff_code))

    def target_allowed(self, target, anchor):
        if super().target_allowed(target, anchor):
            return True
        try:
            keys = ('position', 'velocity', 'kp', 'kd', 'torque')
            return (type(anchor) is int and anchor == self.anchor
                    and type(target['mode']) is int and target['mode'] == 1
                    and all(type(target[k]) in (int, float) and math.isfinite(target[k]) for k in keys)
                    and tuple(target[k] for k in keys[:4]) in self._probe_targets
                    and abs(target['torque']) <= self.maximum)
        except (KeyError, TypeError, ValueError, OverflowError):
            return False


class ProbeNativePhaseGuard:
    """One instance per ordered target or raw-TX lane; feed non-neutral commands.

    The source permits entry in [1.5,4.5). The first observed P0 command may
    arrive within its existing 50ms validity period. This is an observation
    bound, not permission to publish past the source's 4.5s entry deadline.
    Use the actual raw-TX timestamp in the wire lane. The enclosing monitor
    owns neutral recognition, source identity, endpoint and failure latching.
    """
    def __init__(self):
        self.first_p0 = None
        self.last = None

    def observe(self, p_code, at, started):
        if (type(p_code) is not int or p_code not in (0, 164)
                or type(at) not in (int, float) or not math.isfinite(at) or at < 0
                or (self.last is not None and at < self.last)):
            return False
        if p_code == 164:
            if self.first_p0 is not None:
                return False
        else:
            if (type(started) not in (int, float) or not math.isfinite(started) or started <= 0
                    or at < started + 1.5 or at >= started + 26.):
                return False
            if self.first_p0 is None:
                if at >= started + 4.5 + .05:
                    return False
                self.first_p0 = at
        self.last = at
        return True
