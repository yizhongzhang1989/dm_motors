"""The 64-knot B input used by the retained session227 mechanical models."""
import bisect
import math

DURATION = 1.2
KNOTS = ((0., None), (.002, 2050)) + tuple(
    (.200 + i * .016, 2051 + i) for i in range(61)) + ((DURATION, None),)


def plan_rows():
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0.,
                 kd=819.5 * 5 / 4095,
                 torque=0. if code is None else (code + .5) * 20 / 4095 - 10)
            for t, code in KNOTS]


def code_at(elapsed):
    if not math.isfinite(elapsed):
        raise ValueError('Nonfinite input time')
    index = max(0, bisect.bisect_right([t for t, _ in KNOTS], elapsed) - 1)
    code = KNOTS[index][1]
    return 2047 if code is None else code


def codes_between(first, last):
    if not (math.isfinite(first) and math.isfinite(last) and first <= last):
        raise ValueError('Invalid input interval')
    return {code_at(first), code_at(last)} | {
        2047 if code is None else code for t, code in KNOTS if first <= t <= last}


def torque_code(value):
    if not math.isfinite(value) or not -10 <= value <= 10:
        raise ValueError('Invalid requested torque')
    return int((value + 10) * 4095 / 20)
