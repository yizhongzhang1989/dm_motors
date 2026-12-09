"""Offline C torque-response probe design; this module cannot command hardware.

Balanced excitation removes net commanded impulse and its first time moment.
That property is not a statement about physical impulse, zero shaft movement,
calibration, or hardware admission. A guarded source/parent must be qualified.
"""
from dataclasses import dataclass


STEP = 0.002
TORQUE_LIMIT = 10.0
BRAKE_D_CODE = 327
POSITIVE_CODE = 2054
NEGATIVE_CODE = 2041
PREFIX_TICKS = 100
SUFFIX_TICKS = 252
PHASE_TICKS = (4, 8, 16)
CYCLES = 8


@dataclass(frozen=True)
class Point:
    tick: int
    phase: str
    damping_code: int
    torque_code: int

    def csv_row(self):
        # Half-bin requests select the stated floor-codec bins unambiguously.
        return dict(time=self.tick * STEP, axis=3, position=0.0, velocity=0.0,
                    kp=0.0, kd=(self.damping_code + 0.5) * 5 / 4095
                    if self.damping_code else 0.0,
                    torque=(self.torque_code + 0.5) * 20 / 4095 - 10)

    def decoded(self):
        return (self.damping_code * 5 / 4095,
                self.torque_code * 20 / 4095 - 10)


def design():
    """Return a finite 2 ms plan, excluding the source's terminal withdrawal."""
    points = []

    def append(phase, damping, code):
        points.append(Point(len(points), phase, damping, code))

    def brake(phase, ticks):
        # Midpoint FF approximately offsets D * decoded(v_ref=0).
        # The remaining mean bias is explicitly reported by the design review.
        for i in range(ticks):
            append(phase, BRAKE_D_CODE, (2049, 2048, 2048, 2049)[i % 4])

    brake('settle', PREFIX_TICKS)
    for length in PHASE_TICKS:
        codes = ([POSITIVE_CODE] * length + [NEGATIVE_CODE] * (2 * length)
                 + [POSITIVE_CODE] * length)
        for _ in range(CYCLES):
            for code in codes:
                append(f'excite_{length}', 0, code)
    brake('brake', SUFFIX_TICKS)
    return tuple(points)


def integer_moments(points):
    """Exact moments in half torque-code units and midpoint tick units."""
    amplitudes = [2 * p.torque_code - 4095 for p in points]
    return (sum(amplitudes),
            sum((2 * i + 1) * value for i, value in enumerate(amplitudes)))
