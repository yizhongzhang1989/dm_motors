"""Finite long outward free stroke, with predeclared steady-speed window.

Same loader P/D and control limits; new directional geometry must also govern
disabled restoration. No motor I/O or motion admission in this module.
"""
from free_speed_sweep import (
    POSITION_BIN, LOWER, UPPER, P_CODE, D_CODE, finite,
    integrated_edge, leg_position,
)

DURATION, TRAVEL, RESERVE, EDGE = 26., .40, .15, .25
LEGS = ((1., 15.25, -.02),)
FINAL_START, FINAL_RATE = 25., -.05
PHASES = (0., 1., 16.25, 25., 26.)
MOTION_WINDOWS = ((4., 15., -.02),)
PLATEAU_WINDOWS = ((19.5, 21.5), (22., 24.))
FINAL_CLEARANCE_WINDOW = (24., 25.5)
MIN_FREE_CLEARANCE = RESERVE
MOVING_RELEASE_WINDOW = .5
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -.34375, 0.
NOMINAL_SPEED_MAX = .05


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite long free input')
    position = leg_position(t-1., 15.25, -.02)
    elapsed = t-FINAL_START
    if elapsed > 0:
        position += FINAL_RATE*(EDGE*integrated_edge(elapsed/EDGE)
                                if elapsed < EDGE else elapsed-EDGE/2)
    return position


def target_at(index, anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor+round(displacement(index/500.)/POSITION_BIN)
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
    return max(origin-.05, LOWER+RESERVE), min(origin+TRAVEL, UPPER-RESERVE)


def check_position(axis, position, origin):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError(f'Long free position boundary on axis {axis}: {position} outside [{lo}, {hi}]')


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current coordinates required')
    clearance = positions[2]-LOWER
    if (clearance < RESERVE+.05+POSITION_BIN
            or UPPER-positions[2] < RESERVE+TRAVEL+POSITION_BIN):
        raise ValueError('Free entry lacks directional stroke and surface reserve')
    if not (-12.5+.05+POSITION_BIN <= positions[1] <= 12.5-TRAVEL-POSITION_BIN
            and -12.5+TRAVEL+POSITION_BIN <= positions[3] <= 12.5-.05-POSITION_BIN):
        raise ValueError('A/C directional native headroom unavailable')
    return dict(clearance=clearance, commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
                spatial_bounds={a: position_bounds(a, p) for a, p in positions.items()},
                nominal_command_speed_max=NOMINAL_SPEED_MAX, speed_limit=.5,
                native_effort_limit=.8, free_surface_reserve=RESERVE,
                hardware_admission=False, contact_proven=False,
                free_region_qualified=False, target_excursion_is_not_actual_travel=True)
