"""Matched negative constant41 input; offline preparation, no runtime admission."""

DURATION = 1.2
DRIVE_AFTER = .3
TRANSIT = .03
MAX_TRAVEL = .20


def plan_rows(direction=-1):
    if type(direction) is not int or direction != -1:
        raise ValueError('Only the prospective negative constant41 input is defined')
    codes = (None, 2050, 2009, 2009, None)
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0., kd=(819+.5)*5/4095,
                 torque=0. if code is None else (code+.5)*20/4095-10)
            for t, code in zip((0., .002, .3, .4, DURATION), codes)]
