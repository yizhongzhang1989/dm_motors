"""Finite P0/D1 loading followed by force removal with damping retained."""
import bisect
import math

MODES = ('step', 'ramp100ms')
DURATION = 1.2
RELEASE_START = .800


def knots(mode):
    if mode not in MODES:
        raise ValueError('Unknown active unload mode')
    prefix = ((0., None), (.002, 2050)) + tuple(
        (.200 + i * .016, 2051 + i) for i in range(38))
    release = ((RELEASE_START, 2050),) if mode == 'step' else tuple(
        (RELEASE_START + i * .002, math.floor(2088 - 38 * i / 50 + .5))
        for i in range(51))
    return prefix + release + ((DURATION, None),)


def release_complete(mode):
    if mode not in MODES:
        raise ValueError('Unknown active unload mode')
    return .800 if mode == 'step' else .900


def plan_rows(mode):
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0.,
                 kd=819.5 * 5 / 4095,
                 torque=0. if code is None else (code + .5) * 20 / 4095 - 10)
            for t, code in knots(mode)]


def code_at(elapsed, mode):
    if not math.isfinite(elapsed):
        raise ValueError('Nonfinite input time')
    rows = knots(mode)
    i = max(0, bisect.bisect_right([t for t, _ in rows], elapsed) - 1)
    return 2047 if rows[i][1] is None else rows[i][1]


def codes_between(first, last, mode):
    if not (math.isfinite(first) and math.isfinite(last) and first <= last):
        raise ValueError('Invalid input interval')
    return {code_at(first, mode), code_at(last, mode)} | {
        2047 if code is None else code for t, code in knots(mode) if first <= t <= last}
