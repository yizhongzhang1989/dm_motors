"""Passive finite input envelopes for the frozen native211 diagnostic.

Online phase envelopes allow bounded transport/sample uncertainty; they are
not exact waveform execution evidence. The offline command/raw audit must
independently match every producer sample to the immutable plan.
"""
import math
from ac_balanced_frequency_profile import ANCHOR, A_END, C_END, codes_at, target_at, encode

BASE_A = codes_at(1, 0)
BASE_C = codes_at(3, 0)
KEYS = ('mode', 'position', 'velocity', 'kp', 'kd', 'torque')
TABLE = {a: tuple(codes_at(a, i) for i in range((A_END if a == 1 else C_END)+1)) for a in (1, 3)}
ALLOWED = {a: frozenset(rows) for a, rows in TABLE.items()}
TARGETS = {a: frozenset(tuple(target_at(a, i)[k] for k in KEYS)
                      for i in range(len(rows))) for a, rows in TABLE.items()}


def target_allowed_axis(target, axis):
    try:
        return (type(target['mode']) is int and target['mode'] == 1
                and all(type(target[k]) in (int, float) and math.isfinite(target[k]) for k in KEYS)
                and tuple(target[k] for k in KEYS) in TARGETS[axis])
    except (KeyError, TypeError, ValueError):
        return False


def a_target_allowed(target):
    return target_allowed_axis(target, 1)


def target_allowed(target, anchor):
    return type(anchor) is int and anchor == ANCHOR and target_allowed_axis(target, 3)


def wire_allowed_axis(codes, axis):
    return (len(codes) == 5 and all(type(x) is int for x in codes)
            and tuple(codes) in ALLOWED[axis])


def wire_allowed(codes, anchor):
    return type(anchor) is int and anchor == ANCHOR and wire_allowed_axis(codes, 3)


def phase_allowed(axis, codes, start, stamp, *, raw=False):
    if not wire_allowed_axis(codes, axis):
        return False
    if start is None:
        return tuple(codes) == TABLE[axis][0]
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in (start, stamp)):
        return False
    elapsed = stamp-start
    # Added phase guard, separate from unchanged 20ms raw/feedback/source age
    # guards. Target: at most20ms from sampling to source stamp; raw: another
    #20ms transport window. Two ms accommodates the 500Hz knot boundary and
    # paired ROS/steady timestamp uncertainty. Exact timestamps are audited.
    back = .040 if raw else .020
    if elapsed < -.002 or elapsed > len(TABLE[axis])/500+back:
        return False
    lo = max(0, min(len(TABLE[axis])-1, math.floor((elapsed-back)*500)))
    hi = max(0, min(len(TABLE[axis])-1, math.floor((elapsed+.002)*500)))
    return tuple(codes) in TABLE[axis][lo:hi+1]


def target_phase_allowed(axis, target, start, stamp):
    return target_allowed_axis(target, axis) and phase_allowed(axis, encode(target), start, stamp)


def a_zero_witness(wire_history, first_c_zero):
    eligible = [r for r in wire_history if r['time'] <= first_c_zero]
    if not eligible:
        raise ValueError('C zero lacks preceding A baseline raw evidence')
    row = eligible[-1]
    if not 0 <= first_c_zero-row['time'] < .020 or tuple(row['codes']) != BASE_A:
        raise ValueError('C zero precedes confirmed A preload removal')
    return dict(C_zero=first_c_zero, A_baseline_time=row['time'], A_codes=list(row['codes']))
