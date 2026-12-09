"""One fixed free-entry motion, with the original 26 s departure input.

Both surfaces remain at least .15 rad away. The source position command
alone proves neither the actual trajectory nor free-space performance.
"""
from positive_departure_settle26 import (
    LOWER, UPPER, POSITION_BIN, finite, P_CODE, D_CODE, SPEED,
    DURATION, PHASES, PLATEAU_WINDOWS, MOTION_WINDOWS,
    displacement as original_displacement, target_at as original_target_at,
)

TRAVEL = LOCAL_TRAVEL = .4
NOMINAL_SPEED_MAX = SPEED
C_RELEASE_DIRECTION = 1
FACE = 'free_departure_held_free'
PROTOCOL = 'fixed_free_departure_settle26_D2_v1'
MIN_CLEARANCE = .15
PENETRATION_LIMIT = 0.


def displacement(t, clearance):
    if not finite(clearance) or not MIN_CLEARANCE <= clearance <= UPPER-LOWER-MIN_CLEARANCE:
        raise ValueError('Free-entry clearance required')
    return original_displacement(t, 0.)


def target_at(index, anchor, clearance):
    displacement(0., clearance)
    return original_target_at(index, anchor, 0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Known axis and finite origin required')
    if axis == 2:
        return max(origin-TRAVEL, LOWER+MIN_CLEARANCE), min(origin+TRAVEL, UPPER-MIN_CLEARANCE)
    return origin-TRAVEL, origin+TRAVEL


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Free spatial bound exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original speed bound exceeded')


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite absolute positions required')
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('Native headroom unavailable')
    if not LOWER+MIN_CLEARANCE+POSITION_BIN <= positions[2] <= UPPER-MIN_CLEARANCE-POSITION_BIN:
        raise ValueError('Free entry lacks both-face reserve')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    gap = UPPER-positions[2]
    result.update(clearance=gap, upper_clearance=gap, duration=DURATION,
                  commanded_C_extrema=[0., .360], maximum_command_excursion=.360,
                  nominal_command_speed_max=SPEED, source_direction_C=1,
                  intended_direction_A_B=-1, local_penetration_limit=0.,
                  release_face=FACE, terminal_hold=[23., 26.],
                  free_response_window=[13., 18.5], requested_A_stroke=.110,
                  original_global_native_travel_guard=.4,
                  required_B_face_clearance=MIN_CLEARANCE,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
