"""Monitor envelope for the optional finite C velocity servo.

P164 preload keeps its existing 0.4 Nm bound. Only P0 requests may reach
0.6 Nm. The independent per-lane phase guard, source reconstruction and full
native effort/speed/travel/withdrawal guards are still required separately.
This module grants no hardware admission.
"""
import math
from probe_native_stroke_envelope import ProbeNativeStrokeEnvelope


class VelocityServoNativeStrokeEnvelope(ProbeNativeStrokeEnvelope):
    servo_maximum = .6
    servo_minimum_ff_code = int((-servo_maximum + 10) / 20 * 4095)
    servo_maximum_ff_code = int((servo_maximum + 10) / 20 * 4095)

    def wire_allowed(self, codes, anchor):
        return (super().wire_allowed(codes, anchor) or
                (type(anchor) is int and anchor == self.anchor
                 and isinstance(codes, (tuple, list)) and len(codes) == 5
                 and all(type(value) is int for value in codes)
                 and tuple(codes[:4]) in self._probe_wire
                 and self.servo_minimum_ff_code <= codes[4] <= self.servo_maximum_ff_code))

    def target_allowed(self, target, anchor):
        if super().target_allowed(target, anchor):
            return True
        try:
            keys = ('position', 'velocity', 'kp', 'kd', 'torque')
            return (type(anchor) is int and anchor == self.anchor
                    and type(target['mode']) is int and target['mode'] == 1
                    and all(type(target[k]) in (int, float) and math.isfinite(target[k]) for k in keys)
                    and tuple(target[k] for k in keys[:4]) in self._probe_targets
                    and abs(target['torque']) <= self.servo_maximum)
        except (KeyError, TypeError, ValueError, OverflowError):
            return False
