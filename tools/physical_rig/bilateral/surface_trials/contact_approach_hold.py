"""Finite negative-face approach/hold proposal and spatial guard; no motor I/O.

The two target plateaus do not themselves prove contact or a measured stiffness.
Actual contact, load and normal release must be evaluated from recorded data.
"""
import math

POSITION_BIN = 25 / 65535
DURATION = 26.
PHASES = (0., 1., 9., 13., 17., 26.)
LOWER = -334.6834718193886
UPPER = -328.99126610741183
TRAVEL = .40
P_CODE, D_CODE = 82, 164
FIRST_PLATEAU, SECOND_PLATEAU = .30, .34


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def smooth(x):
    x = min(1., max(0., x))
    return x*x*x*(10+x*(-15+6*x))


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite contact input')
    if t <= 9.:
        return FIRST_PLATEAU*smooth((t-1.)/8.)
    if t <= 13.:
        return FIRST_PLATEAU
    return FIRST_PLATEAU+(SECOND_PLATEAU-FIRST_PLATEAU)*smooth((t-13.)/4.)


def target_at(index, anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact 500 Hz finite index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native position anchor required')
    code = anchor + round(displacement(index/500.)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Valid axis and origin required')
    if axis == 1:
        return origin-TRAVEL, origin+.05
    if axis == 3:
        return origin-.05, origin+TRAVEL
    # Known negative face only. Preserve historical .05 rad local penetration
    # allowance; opposite-face travel is a different prospective trial.
    return max(origin-TRAVEL, LOWER-.05), min(origin+.05, UPPER-.15)


def check_position(axis, position, origin):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError(f'Contact phase position boundary on axis {axis}: {position} outside [{lo}, {hi}]')


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current coordinates required')
    clearance = positions[2]-LOWER
    if not .24 <= clearance <= .28:
        raise ValueError('Contact input selected only for .24 to .28 rad negative-face clearance')
    if not (-12.5+.40 <= positions[1] <= 12.5-.05 and
            -12.5+.05 <= positions[3] <= 12.5-.40):
        raise ValueError('A/C native range headroom unavailable')
    for a, p in positions.items():
        check_position(a, p, p)
    return dict(clearance=clearance, commanded_C_travel=SECOND_PLATEAU,
                spatial_bounds={a: position_bounds(a, p) for a, p in positions.items()},
                nominal_command_speed_max=1.875*FIRST_PLATEAU/8.,
                speed_limit=.5, native_effort_limit=.8, local_penetration_limit=.05,
                hardware_admission=False, contact_proven=False)
