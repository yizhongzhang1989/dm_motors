"""Prospective bounded B positioning with 400 ms takeup and position hold.

No hardware admission. Model and runtime must both check full native P+D+FF,
fresh anchor binding, absolute geometry, and the complete disabled stop tail.
"""
import math

DURATION = 1.6
DRIVE_AFTER = .3
RAMP_END = .7
STEP_CODES = 79
KP_CODE = 82
KD_CODE = 491
TRANSIT = .045
MAX_TRAVEL = .06


def plan_rows(anchor_code, direction=1):
    if type(direction) is not int or direction != 1:
        raise ValueError('Only inward positive B positioning is defined')
    if type(anchor_code) is not int or not 1 <= anchor_code <= 65534-STEP_CODES:
        raise ValueError('Native position anchor and step must remain inside mapping')
    knots = [(0., 0, None), (.002, 0, 2049)]
    knots += [((150+i)/500, math.floor(79*i/200+.5), 2049) for i in range(201)]
    knots += [(DURATION, STEP_CODES, None)]
    return [dict(time=t, axis=2, position=(anchor_code+delta+.5)*25/65535-12.5,
                 velocity=0., kp=(KP_CODE+.5)*500/4095, kd=(KD_CODE+.5)*5/4095,
                 torque=0. if ff is None else (ff+.5)*20/4095-10)
            for t, delta, ff in knots]
