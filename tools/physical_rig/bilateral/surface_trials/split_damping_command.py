"""Finite B-only damping comparison math; no ROS, hardware, or enable interface."""
import math
SPEC = dict(native_split_code=491, host_time_constant_s=.030, max_host_torque_codes=20,
            maximum_source_gap_ns=4_000_000, first_step_s=.002,
            variants=dict(baseline=dict(drive_code=2101,rest_code=2050,kd_code=819),
                          split=dict(drive_code=2100,rest_code=2049,kd_code=491)))
class Command:
    def __init__(self, variant):
        if variant not in SPEC['variants']:
            raise ValueError('Unknown fixed comparison variant')
        self.variant = variant
        self.filtered_velocity = 0.0
        self.previous_ns = None
    def update(self, phase, at_ns, centered_velocity):
        if phase not in ('hold', 'drive', 'brake'):
            raise ValueError('Only an active protocol phase may generate a command')
        if type(at_ns) is not int or at_ns < 0:
            raise ValueError('Integer monotonic timestamp required')
        if not math.isfinite(centered_velocity) or abs(centered_velocity) > .5:
            raise ValueError('Centered velocity outside finite comparison bound')
        if self.previous_ns is None:
            elapsed = SPEC['first_step_s']
        else:
            gap = at_ns - self.previous_ns
            if not 0 < gap <= SPEC['maximum_source_gap_ns']:
                raise ValueError('Source cadence outside unchanged 4ms limit')
            elapsed = gap * 1e-9
        p = SPEC['variants'][self.variant]
        filtered = self.filtered_velocity
        correction = 0
        if self.variant == 'split':
            filtered += (1. - math.exp(-elapsed / .030)) * (centered_velocity - filtered)
            wanted = -(1. - 491 * 5. / 4095.) * filtered / (20. / 4095.)
            wanted = min(20., max(-20., wanted))
            correction = math.floor(wanted + .5) if wanted >= 0 else math.ceil(wanted - .5)
        code = p['drive_code' if phase == 'drive' else 'rest_code'] + correction
        kd = 1. if self.variant == 'baseline' else (491 + .5) * 5. / 4095.
        torque = (code + .5) * 20. / 4095. - 10.
        self.previous_ns = at_ns
        self.filtered_velocity = filtered
        return dict(phase=phase,code=code,torque=torque,kd=kd,kd_code=p['kd_code'],
                    correction_code=correction,filtered_velocity=filtered,elapsed_s=elapsed)
