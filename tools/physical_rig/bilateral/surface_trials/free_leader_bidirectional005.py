"""Existing bidirectional005 waveform in the current .6rad free envelope.

No controller change. Full stroke and both actual directions remain bounded
away from both known surfaces; the command is not evidence of actual motion.
"""
from free_bidirectional_005 import (
    displacement as _displacement, target_at as _target_at, PHASES,
    MOTION_WINDOWS, PLATEAU_WINDOWS, MIN_DISPLACEMENT, MAX_DISPLACEMENT,
    NOMINAL_SPEED_MAX, C_RELEASE_DIRECTION, P_CODE, D_CODE, DURATION,
)
from positive_departure_free26 import (
    LOWER, UPPER, POSITION_BIN, finite, physical_entry as old_physical_entry,
    physical_bounds as old_bounds,
)
TRAVEL = LOCAL_TRAVEL = .6
RESERVE = .15
FACE = 'free_bidirectional005_current'
PROTOCOL = 'fixed_free_bidirectional005_current_v1'


def physical_bounds(axis, origin):
    lo, hi = old_bounds(axis, origin)
    return (max(lo, LOWER+RESERVE), min(hi, UPPER-RESERVE)) if axis == 2 else (lo, hi)


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Current free stroke spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original .5rad/s speed exceeded')


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    old_physical_entry(positions)
    if not LOWER+RESERVE+POSITION_BIN <= positions[2] <= UPPER-RESERVE-POSITION_BIN:
        raise ValueError('Free surface reserve unavailable')
    return dict(spatial_bounds={a:physical_bounds(a,p)for a,p in positions.items()},hardware_admission=False)


def entry(positions):
    result=physical_entry(positions)
    clearance=UPPER-positions[2]
    if min(clearance,positions[2]-LOWER) < TRAVEL+RESERVE+POSITION_BIN:
        raise ValueError('Full current .6rad envelope must remain free')
    result.update(clearance=clearance,upper_clearance=clearance,duration=DURATION,
                  commanded_C_extrema=[MIN_DISPLACEMENT,MAX_DISPLACEMENT],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,free_surface_reserve=RESERVE,
                  release_face=FACE,source_direction_C=C_RELEASE_DIRECTION,
                  intended_direction_A_B=-C_RELEASE_DIRECTION,
                  contact_proven=False,free_proven=False,actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result


def displacement(t, clearance):
    if not finite(clearance) or clearance < TRAVEL+RESERVE+POSITION_BIN:
        raise ValueError('Bound free entry required')
    return _displacement(t)


def target_at(index, anchor, clearance):
    displacement(index/500.,clearance)
    return _target_at(index,anchor)
