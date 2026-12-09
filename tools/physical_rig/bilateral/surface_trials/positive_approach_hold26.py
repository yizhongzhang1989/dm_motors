"""One positive-face approach, hold and direct source withdrawal.

The fixed source endpoint includes40mrad beyond the measured face gap.
That command does not prove actual contact, penetration, load or stationarity.
"""
from positive_departure_settle26 import (
    LOWER, UPPER, POSITION_BIN, finite, P_CODE, D_CODE, SPEED,
    displacement as original_displacement,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .4
ENTRY_MIN, ENTRY_MAX = .15, .4-.040-3*POSITION_BIN
PENETRATION_LIMIT = .05
PHASES = (0., 1., 2., 19., 20., 23., 26.)
PLATEAU_WINDOWS = ((23., 26.),)
MOTION_WINDOWS = ((1., 20., -1),)
C_RELEASE_DIRECTION = -1
NOMINAL_SPEED_MAX = SPEED*(ENTRY_MAX+.040)/.360
FACE = 'positive_contact_approach_hold'
PROTOCOL = 'fixed_positive_approach_hold26_D2_v1'


def displacement(t, clearance):
    if not finite(clearance) or not ENTRY_MIN <= clearance <= ENTRY_MAX:
        raise ValueError('Measured free approach gap must fit original travel bound')
    return -(clearance+.040)/.360*original_displacement(t, 0.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Known axis and finite origin required')
    if axis == 2:
        return max(origin-TRAVEL, LOWER+.15), min(origin+TRAVEL, UPPER+PENETRATION_LIMIT)
    return origin-TRAVEL, origin+TRAVEL


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Original contact spatial bound exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original global speed bound exceeded')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('Original near-face speed bound exceeded')


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite absolute positions required')
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('Native headroom unavailable')
    if not LOWER+.15+POSITION_BIN <= positions[2] <= UPPER+PENETRATION_LIMIT-POSITION_BIN:
        raise ValueError('Disabled contact-domain reserve unavailable')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    gap = UPPER-positions[2]
    end = displacement(DURATION, gap)
    if abs(end)+2*POSITION_BIN >= TRAVEL:
        raise ValueError('Prospective command lacks original travel reserve')
    result.update(clearance=gap, upper_clearance=gap, duration=DURATION,
                  commanded_C_extrema=[end, 0.], maximum_command_excursion=abs(end),
                  nominal_command_speed_max=SPEED*(gap+.040)/.360,
                  source_direction_C=-1, intended_loading_direction_A_B=1,
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  terminal_hold=[23., 26.], original_global_native_travel_guard=.4,
                  contact_proven=False, load_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
