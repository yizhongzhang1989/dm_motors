"""26s near-face two-load input with longer holds and fixed normal withdrawal.

C references clearance+.070 and clearance+.090. P82/D164 unchanged.
Actual local bounds remain +/-0.10rad, not the command-reference amplitude.
No motor I/O; position, native effort, source freshness and STOP guards remain.
"""
import math
from approach_lower46 import LOWER, UPPER, POSITION_BIN

DURATION, TRAVEL = 26., .20
LOCAL_TRAVEL = .10
# Absolute B coordinates are about -335rad; subtraction loses sub-picoradian precision.
ENTRY_ARITHMETIC_EPSILON = 1e-12
PHASES = (0., 1., 13., 17., 21., 26.)
P_CODE, D_CODE = 82, 164


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def smooth(t):
    x = min(1., max(0., t))
    return x*x*x*(10+x*(-15+6*x))


def displacement(t, clearance):
    if not finite(t) or not 0 <= t <= 26. or not finite(clearance) or not .004-ENTRY_ARITHMETIC_EPSILON <= clearance <= .015+ENTRY_ARITHMETIC_EPSILON:
        raise ValueError('Finite26s input and measured4..15mrad clearance required')
    if t <= 13.: return (clearance+.070)*smooth((t-1.)/12.)
    if t <= 17.: return clearance+.070
    return clearance+.070+.020*smooth((t-17.)/4.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535: raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    if axis in (1, 3): return origin-LOCAL_TRAVEL, origin+LOCAL_TRAVEL
    return max(origin-LOCAL_TRAVEL, LOWER-.05), min(origin+LOCAL_TRAVEL, UPPER-.15)


def check_sample(axis, position, origin, velocity):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Contact entry spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Contact entry speed exceeds .5rad/s')
    if axis == 2 and position-LOWER < .03 and abs(velocity) > .20:
        raise ValueError('B speed inside30mrad contact region exceeds .20rad/s')


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    clearance = positions[2]-LOWER
    displacement(26., clearance)
    bounds = {a: position_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance, duration=26., spatial_bounds=bounds,
                commanded_C_extrema=[0., clearance+.090],
                first_plateau=clearance+.070, second_plateau=clearance+.090,
                nominal_command_speed_max=max(1.875*(clearance+.070)/12., 1.875*.020/4.),
                local_penetration_limit=.05, hardware_admission=False,
                contact_proven=False, target_excursion_is_not_actual_travel=True)
