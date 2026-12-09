"""Passive envelope for the fixed P82/D32 lower-contact input.

This is only an input bound. Source identity, immutable plan, sequence,
native torque, timing and raw/typed joins remain separate requirements.
"""
import math


def wire_allowed(codes, anchor):
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        return False
    return (len(codes) == 5 and all(type(c) is int for c in codes)
            and tuple(codes[:4]) == (anchor, 2047, 82, 32)
            and 2047 - 116 <= codes[4] <= 2047 + 125)


def target_allowed(target, anchor):
    try:
        keys = ('position', 'velocity', 'kp', 'kd', 'torque')
        if (type(target['mode']) is not int or target['mode'] != 1
                or any(type(target[k]) not in (int, float)
                       or not math.isfinite(target[k]) for k in keys)):
            return False
        if (target['position'] != (anchor + .5) * 25 / 65535 - 12.5
                or target['velocity'] != 0.
                or target['kp'] != 82.5 * 500 / 4095
                or target['kd'] != 32.5 * 5 / 4095):
            return False
        torque_code = int((target['torque'] + 10) * 4095 / 20)
        return (wire_allowed((anchor, 2047, 82, 32, torque_code), anchor)
                and abs(target['torque'] - (torque_code - 2047) * 20 / 4095) < 1e-12)
    except (KeyError, TypeError, ValueError, OverflowError):
        return False
