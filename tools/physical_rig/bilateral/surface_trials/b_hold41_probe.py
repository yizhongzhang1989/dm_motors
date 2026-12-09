"""Prospective constant41-code B input; offline preparation only.

Retain Kd819 and the onset-timed finite-stop contract. Hardware admission must
independently bind current geometry, full native torque and stop uncertainty.
"""

DURATION = 1.2
DRIVE_AFTER = .3
TRANSIT = .03
MAX_TRAVEL = .20


def plan_rows(direction=1):
    if type(direction) is not int or direction != 1:
        raise ValueError('Only the prospective positive constant41 input is defined')
    codes = (None,2050,2091,2091,None)
    return [dict(time=t,axis=2,position=0.,velocity=0.,kp=0.,kd=(819+.5)*5/4095,
                 torque=0. if code is None else (code+.5)*20/4095-10)
            for t,code in zip((0.,.002,.3,.4,DURATION),codes)]
