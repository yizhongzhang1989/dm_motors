"""Offline-only C position takeup counterfactual for the frozen FF61 stroke.

Adds a bounded 56-code bias in 250 ms at initial motion and each reversal.
It changes the loading input, not the bilateral controller or scoring windows.
No transport, calibration or hardware admission is provided here.
"""
from slow_stroke_envelope import SlowStrokeEnvelope

INDICES = (0, 500, 625, 2500, 2625, 6500, 6625, 13000)
BIASES = (0, 0, 56, 56, 0, 0, 56, 56)


def bias_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Integer index in the fixed 26 s plan required')
    for j in range(1, len(INDICES)):
        if index <= INDICES[j]:
            d = INDICES[j] - INDICES[j - 1]
            n = BIASES[j - 1] * d + (BIASES[j] - BIASES[j - 1]) * (index - INDICES[j - 1])
            return (n + d // 2) // d
    raise AssertionError('Missing finite takeup interval')


class TakeupStrokeEnvelope(SlowStrokeEnvelope):
    def __init__(self, anchor):
        if type(anchor) is not int or not 0 <= anchor - 210 <= anchor + 423 <= 65535:
            raise ValueError('Native anchor must contain stroke plus takeup')
        super().__init__(anchor)

    def selected(self, index):
        p, v, kp, kd, ff = super().selected(index)
        return p + bias_code(index), v, kp, kd, ff

    def _target_tuple(self, index):
        _, v, kp, kd, ff = super()._target_tuple(index)
        position = (self.selected(index)[0] + .5) * 25 / 65535 - 12.5
        return position, v, kp, kd, ff

    def validate_plan(self, rows):
        result = super().validate_plan(rows)
        return dict(result, takeup_bias_codes=56, takeup_ramp_samples=125,
                    hardware_admission=False)
