"""Finite withdrawal from the mapped negative face toward the free region.

C moves negative; A and B should move positive. Actual motion and final surface
clearance must be measured. This proposal performs no I/O and grants no motion
admission, free-motion qualification, contact proof or stiffness qualification.
"""
from contact_approach_hold import (
    POSITION_BIN, DURATION, PHASES, LOWER, UPPER, TRAVEL, P_CODE, D_CODE,
    FIRST_PLATEAU, SECOND_PLATEAU, finite, displacement as approach_displacement,
)

MIN_DISPLACEMENT, MAX_DISPLACEMENT = -SECOND_PLATEAU, 0.
PLATEAU_WINDOWS = ((9.5, 12.5), (18., 23.))
FINAL_CLEARANCE_WINDOW = (24., 25.5)
MIN_FREE_CLEARANCE = .15
NOMINAL_SPEED_MAX = 1.875*FIRST_PLATEAU/8.


def displacement(t):
    return -approach_displacement(t)


def target_at(index, anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index/500.)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Valid axis and origin required')
    if axis == 1:
        return origin-.05, origin+TRAVEL
    if axis == 3:
        return origin-TRAVEL, origin+.05
    return max(origin-.05, LOWER-.05), min(origin+TRAVEL, UPPER-.15)


def check_position(axis, position, origin):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError(f'Withdrawal position boundary on axis {axis}: {position} outside [{lo}, {hi}]')


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current coordinates required')
    clearance = positions[2]-LOWER
    if not -.005 <= clearance <= .02:
        raise ValueError('Withdrawal requires the declared near-negative-face entry')
    if not (-12.5+.05 <= positions[1] <= 12.5-TRAVEL and
            -12.5+TRAVEL <= positions[3] <= 12.5-.05):
        raise ValueError('A/C directional native headroom unavailable')
    for axis, position in positions.items():
        check_position(axis, position, position)
    return dict(clearance=clearance, commanded_C_travel=-SECOND_PLATEAU,
                spatial_bounds={a: position_bounds(a, p) for a, p in positions.items()},
                nominal_command_speed_max=NOMINAL_SPEED_MAX,
                speed_limit=.5, native_effort_limit=.8, local_penetration_limit=.05,
                hardware_admission=False, contact_proven=False,
                free_region_qualified=False, target_excursion_is_not_actual_travel=True)
