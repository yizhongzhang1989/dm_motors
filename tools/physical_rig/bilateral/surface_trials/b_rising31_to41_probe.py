"""Offline-only bounded B input for checking low-speed breakaway history.

P=0 throughout. Preserve the existing 1.2 s, native D819, 30 mrad finite-stop
contract; runtime/physics admission is still required separately.
"""

DURATION = 1.2
DRIVE_AFTER = .3
TRANSIT = .03
MAX_TRAVEL = .20


def plan_rows(direction=1):
    if type(direction) is not int or direction != 1:
        raise ValueError('Only the prospective positive rising31to41 input is defined')
    knots = [(0., None), (.002, 2050)]
    knots += [((300 + 30*i)/1000, 2081+i) for i in range(11)]
    knots.append((DURATION, None))
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0.,
                 kd=(819+.5)*5/4095,
                 torque=0. if code is None else (code+.5)*20/4095-10)
            for t, code in knots]
