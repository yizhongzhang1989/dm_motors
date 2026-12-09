"""Prospective offline B-only onset/history comparison; no hardware entry point.

Both inputs end at 1.2 s. A separate supervisor must bind the current geometry,
stop/timing limits and exact native output before any hardware use.
"""

PROFILES = ('cold31', 'prime41_to31')
DURATION = 1.2
DRIVE_AFTER = .5
TRANSIT = .03
MAX_TRAVEL = .20


def plan_rows(profile, direction=1):
    if profile not in PROFILES or type(direction) is not int or direction != 1:
        raise ValueError('Only the two prospective positive B inputs are defined')
    codes = (None, 2050, 2081 if profile == 'cold31' else 2091, 2081, None)
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0.,
                 kd=(819+.5)*5/4095,
                 torque=0. if code is None else (code+.5)*20/4095-10)
            for t, code in zip((0., .002, .3, .4, DURATION), codes)]
