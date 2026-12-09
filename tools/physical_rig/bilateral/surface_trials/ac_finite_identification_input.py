"""Exact slow2 input contract; no motor I/O or execution admission.

The endpoint row closes the CSV interpolation interval. Producers must stop
publishing at 26 s and supervisors must separately prove the direct FD path.
This module does not implement that stop protocol.
"""
import math

from ac_balanced_frequency_profile import encode
from ac_slow_damped_identification_profile import END, RATE, codes_at, target_at

KEYS = ('mode', 'position', 'velocity', 'kp', 'kd', 'torque')
CSV_KEYS = {'time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque'}
TABLE = {axis: tuple(codes_at(axis, i) for i in range(END + 1))
         for axis in (1, 3)}
TARGETS = {axis: frozenset(tuple(target_at(axis, i)[k] for k in KEYS)
                           for i in range(END + 1)) for axis in (1, 3)}


def validate_plan(rows, axis):
    if type(axis) is not int or axis not in TABLE or len(rows) != END + 1:
        raise ValueError('One complete 26 s A or C plan is required')
    for i, row in enumerate(rows):
        expected = target_at(axis, i)
        if (set(row) != CSV_KEYS or str(row['axis']) != str(axis)
                or float(row['time']) != i / RATE
                or any(float(row[k]) != expected[k] for k in KEYS if k != 'mode')
                or encode(expected) != TABLE[axis][i]):
            raise ValueError(f'Finite identification input differs at axis {axis}, row {i}')
    return dict(axis=axis, knots=END + 1, duration=END / RATE,
                first_codes=TABLE[axis][0], final_codes=TABLE[axis][-1])


def target_allowed_axis(target, axis):
    try:
        return (type(axis) is int and axis in TARGETS
                and type(target['mode']) is int and target['mode'] == 1
                and all(type(target[k]) in (int, float) and math.isfinite(target[k])
                        for k in KEYS)
                and tuple(target[k] for k in KEYS) in TARGETS[axis])
    except (KeyError, TypeError, ValueError):
        return False


def phase_allowed(axis, codes, start, stamp, *, raw=False):
    """Bounded online envelope; exact sample/wire replay remains mandatory."""
    if (type(axis) is not int or axis not in TABLE or len(codes) != 5
            or any(type(c) is not int for c in codes)):
        return False
    if start is None:
        return tuple(codes) == TABLE[axis][0]
    if any(type(t) not in (int, float) or not math.isfinite(t) for t in (start, stamp)):
        return False
    elapsed = stamp - start
    back = .040 if raw else .020
    # Raw delivery may follow a valid pre-end publication. A producer may not
    # use that delivery allowance to publish beyond the finite endpoint.
    if elapsed < -.002 or elapsed >= END / RATE + (back if raw else 0.):
        return False
    lo = max(0, min(END - 1, math.floor((elapsed - back) * RATE)))
    hi = max(0, min(END - 1, math.floor((elapsed + .002) * RATE)))
    return tuple(codes) in TABLE[axis][lo:hi + 1]


def target_phase_allowed(axis, target, start, stamp):
    return (target_allowed_axis(target, axis)
            and phase_allowed(axis, encode(target), start, stamp))
