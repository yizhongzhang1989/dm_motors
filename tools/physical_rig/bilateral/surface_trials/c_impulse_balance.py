"""Finite probe correction using the mean of the observed CAN impulse.

No ROS or motor I/O. This is a diagnostic input, not a bilateral controller.
The independent CommandImpulseGuard remains responsible for the original
75 uNm s limit. Corrections never increase the probe's torque-code envelope.
"""
from collections import deque
from c_periodic_probe import POINTS, PREFIX_TICKS, PHASE_TICKS, STEP_NS, torque_code

WINDOW_NS = 4 * PHASE_TICKS * STEP_NS
# One changed point changes the nominal cycle impulse by 4,000,000 half-code ns.
# Use half that increment as the mean-impulse deadband.
DEADBAND_CODE_NS = 2_000_000


class CycleImpulseBalance:
    def __init__(self):
        self.samples = deque()
        self.index = -1
        self.correction = 0
        self.decisions = []

    def record(self, guard):
        """Record only after a successful, lossless guard.observe call."""
        if guard.enabled_at is None or guard.disabled_at is not None:
            return
        sample = (guard.last_tx, guard.code_time, guard.signed_code)
        if self.samples:
            previous = self.samples[-1]
            if sample[0] <= previous[0]:
                raise ValueError('Strictly increasing observed TX required')
            if sample[1] != previous[1] + previous[2] * (sample[0] - previous[0]):
                raise ValueError('Observed impulse ledger is discontinuous')
        elif sample[:2] != (guard.enabled_at, 0):
            raise ValueError('Observe FC before integrating the probe')
        self.samples.append(sample)
        start = sample[0] - WINDOW_NS
        while len(self.samples) > 2 and self.samples[1][0] <= start:
            self.samples.popleft()

    def mean_integral(self):
        """Exact twice-area and duration of the last observed 64 ms interval.

        Integration ends at the newest observed TX, never extrapolates an
        unobserved command, and uses the linear impulse between transmissions.
        """
        if not self.samples or self.samples[-1][0] - self.samples[0][0] < WINDOW_NS:
            return None
        start = self.samples[-1][0] - WINDOW_NS
        area_twice = 0
        for first, last in zip(self.samples, list(self.samples)[1:]):
            lo = max(first[0], start)
            if last[0] <= lo:
                continue
            initial = first[1] + first[2] * (lo - first[0])
            area_twice += (initial + last[1]) * (last[0] - lo)
        return area_twice, 2 * WINDOW_NS

    def code(self, index):
        if type(index) is not int or index != self.index + 1 or not 0 <= index < POINTS:
            raise ValueError('One consecutive finite source index required')
        self.index = index
        nominal = torque_code(index)
        if index < PREFIX_TICKS:
            return nominal
        phase = (index - PREFIX_TICKS) % (4 * PHASE_TICKS)
        if phase == 0:
            mean = self.mean_integral()
            self.correction = 0
            if mean is not None:
                area, denominator = mean
                if area > DEADBAND_CODE_NS * denominator:
                    self.correction = -1
                elif area < -DEADBAND_CODE_NS * denominator:
                    self.correction = 1
            self.decisions.append(dict(index=index, mean=mean, correction=self.correction))
        # Reduce the area of one pulse only, early enough to precede its extremum.
        # Positive mean: reduce the first positive lobe. Negative mean: reduce
        # the negative lobe. Same four FF codes as the original probe/neutral.
        if self.correction == -1 and phase == 0:
            return 2048
        if self.correction == 1 and phase == 15:
            return 2047
        return nominal
