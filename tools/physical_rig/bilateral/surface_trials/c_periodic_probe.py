"""Finite low-amplitude identification input. No motor or ROS interface.

This is a candidate diagnostic, not bilateral control or hardware admission.
The command impulse below is a CAN-domain quantity, not measured shaft impulse.
"""
from dataclasses import dataclass

STEP_NS = 2_000_000
VALID_NS = 4_000_000
PHASE_TICKS = 8
CYCLES = 192
PREFIX_TICKS = 2
EXCITATION_POINTS = CYCLES * 4 * PHASE_TICKS
POINTS = PREFIX_TICKS + EXCITATION_POINTS
MAX_CODE = 3  # Signed half-code units: decoded torque = code * 10 / 4095.
IMPULSE_BUDGET = 75e-6
BUDGET_CODE_NS = 30_712_500
STOP_DISPATCH_NS = 4_000_000
FIRST_TARGET_NS = 20_000_000
# Frozen 32-point symmetric optimum from c_impulse_waveform_design.design(32).
# 15.625 Hz on the ideal 2 ms grid; zero zeroth/first moments per cycle.
CYCLE_CODES = (3, 1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, -1, -3,
               -3, -1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, 1, 3)


def torque_code(tick):
    if type(tick) is not int or not 0 <= tick < POINTS:
        raise ValueError('Finite integer input index required')
    # Two positive half-code frames offset the nominal four milliseconds of
    # negative neutral preload. Actual timing stays in the impulse guard; this
    # fixed prefix does not assert zero physical or transmitted impulse.
    if tick < PREFIX_TICKS:
        return 2048
    phase = (tick - PREFIX_TICKS) % (4 * PHASE_TICKS)
    return (4095 + CYCLE_CODES[phase]) // 2


def frame(code):
    if type(code) is not int or code not in (2046, 2047, 2048, 2049):
        raise ValueError('Probe or neutral torque code required')
    return [127, 255, 127, 240, 0, 0, code >> 8, code & 255]


def target(tick):
    code = torque_code(tick)
    return dict(mode=1, position=0., velocity=0., kp=0., kd=0.,
                torque=(code + .5) * 20 / 4095 - 10,
                velocity_limit=0., current_ratio=0.)


@dataclass
class CommandImpulseGuard:
    """Integrate observed C TX frames, including expired-target neutral frames.

    Require a neutral preload immediately before FC. The selected Bus::enable
    sends that frame before FC. Between observed transmissions the check uses
    the maximum allowed torque, so it does not assume a queued frame's value.
    A fresh, lossless TX observer and bounded STOP dispatch remain caller duties.
    """
    enabled_at: int | None = None
    disabled_at: int | None = None
    last_tx: int | None = None
    preload_at: int | None = None
    signed_code: int = -1
    code_time: int = 0
    first_input_at: int | None = None
    peak_bound_code_ns: int = 0

    def observe(self, data, sent_ns, observed_ns):
        if (type(sent_ns) is not int or type(observed_ns) is not int or
                sent_ns < 0 or observed_ns < sent_ns or
                len(data) != 8 or any(type(v) is not int or not 0 <= v <= 255 for v in data)):
            raise ValueError('Valid C TX bytes and monotonic timestamps required')
        if self.last_tx is not None and sent_ns <= self.last_tx:
            raise ValueError('C TX chronology or duplicate')
        if data == [255] * 7 + [252]:
            if (self.enabled_at is not None or self.preload_at is None or
                    not 0 <= sent_ns - self.preload_at <= STOP_DISPATCH_NS):
                raise ValueError('One enable with an observed neutral preload required')
            self.enabled_at = sent_ns
        elif data == [255] * 7 + [253]:
            if self.enabled_at is not None and self.disabled_at is None:
                self._integrate(sent_ns)
                self.disabled_at = sent_ns
        else:
            code = ((data[6] & 15) << 8) | data[7]
            if data != frame(code):
                raise ValueError('Only exact P0/D0 probe and neutral frames allowed')
            if self.disabled_at is not None:
                raise ValueError('Motor target after FD')
            if self.enabled_at is None:
                if code != 2047:
                    raise ValueError('Only neutral preload before FC')
                self.preload_at = sent_ns
            else:
                self._integrate(sent_ns)
                if code != 2047 and self.first_input_at is None:
                    self.first_input_at = sent_ns
            self.signed_code = 2 * code - 4095
        self.last_tx = sent_ns
        if observed_ns - sent_ns > STOP_DISPATCH_NS:
            raise ValueError('C TX observer exceeded 4 ms delivery')

    def _integrate(self, sent_ns):
        self.code_time += self.signed_code * (sent_ns - self.last_tx)

    def check(self, now_ns):
        if type(now_ns) is not int or self.last_tx is not None and now_ns < self.last_tx:
            raise ValueError('Monotonic guard time required')
        if self.enabled_at is None or self.disabled_at is not None:
            return dict(stop=False, reason=None, impulse=self.code_time * 10 / (4095 * 1e9))
        bound = abs(self.code_time) + MAX_CODE * (now_ns - self.last_tx)
        self.peak_bound_code_ns = max(bound, self.peak_bound_code_ns)
        reason = None
        if bound > BUDGET_CODE_NS:
            reason = 'command_impulse'
        elif self.first_input_at is None and now_ns - self.enabled_at > FIRST_TARGET_NS:
            reason = 'no_first_target'
        return dict(stop=reason is not None, reason=reason,
                    impulse=self.code_time * 10 / (4095 * 1e9),
                    impulse_bound=bound * 10 / (4095 * 1e9))
