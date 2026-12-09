"""Passive finite C input envelopes; full native torque guards remain separate.

This bounds what may be observed online. Source identity, selected immutable
plan, sequence, raw/typed joins and timing remain required by the supervisor.
It does not by itself prove that a frame belongs to the planned time knot.
"""
import math


def loading_wire_allowed(codes, anchor, kp, kd, peak):
    if (type(anchor) is not int or not 0 <= anchor <= 65535-419
            or type(peak) is not int or peak not in (0, 31, 61)
            or type(kp) is not int or not 0 < kp <= 380
            or type(kd) is not int or not 0 < kd <= 655):
        return False
    return (len(codes) == 5 and all(type(c) is int for c in codes)
            and anchor <= codes[0] <= anchor+419
            and tuple(codes[1:4]) == (2047, kp, kd)
            and 2047-peak <= codes[4] <= 2047+peak)


def loading_target_allowed(target, anchor, kp, kd, peak):
    keys = ('position', 'velocity', 'kp', 'kd', 'torque')
    try:
        if (target['mode'] != 1 or any(type(target[k]) not in (int, float)
                or not math.isfinite(target[k]) for k in keys)):
            return False
        if (target['velocity'] != 0. or target['kp'] != (kp+.5)*500/4095
                or target['kd'] != (kd+.5)*5/4095):
            return False
        q = int((target['position']+12.5)*65535/25)
        t = int((target['torque']+10)*4095/20)
        return (loading_wire_allowed((q, 2047, kp, kd, t), anchor, kp, kd, peak)
                and abs(target['torque']-(t-2047)*(20./4095)) < 1e-12)
    except (KeyError, TypeError, ValueError, OverflowError):
        return False



def wire_allowed(codes, anchor):
    return loading_wire_allowed(codes, anchor, 164, 164, 61)


def target_allowed(target, anchor):
    return loading_target_allowed(target, anchor, 164, 164, 61)
