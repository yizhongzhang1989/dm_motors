"""Finite K20 two-load contact task, followed by outward moving release.

Pure trajectory/geometry functions. Loading and motion are intentions until
independently witnessed; this module never grants hardware admission.
"""
from contact_k200_load26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite, smooth,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .42
ENTRY_MIN, ENTRY_MAX = .15, .351
P_CODE, D_CODE = 82, 164
PENETRATION_LIMIT = .05
PHASES = (0., 1., 12., 14., 16., 18., 19., 25.5, 26.)
PLATEAU_WINDOWS = ((12.5, 14.), (16., 18.))
MOTION_WINDOWS = ((23., 25., 1),)
FACE = 'positive_contact_moving'
PROTOCOL = 'fixed_positive_k20_two_load_departure26_v1'
C_RELEASE_DIRECTION = 1


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= ENTRY_MAX+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s and measured150..351mrad positive entry required')
    first = clearance + .045
    if t <= 12.:
        return -first*smooth((t-1.)/11.)
    if t <= 14.:
        return -first
    if t <= 16.:
        return -(first+.015*smooth((t-14.)/2.))
    second = first+.015
    if t <= 18.:
        return -second
    if t <= 19.:
        u = t-18.
        return -second+.03*(2.5*u**4-3.*u**5+u**6)
    return -second+.03*(.5+t-19.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    if axis in (1, 3):
        return origin-LOCAL_TRAVEL, origin+LOCAL_TRAVEL
    return max(origin-LOCAL_TRAVEL, LOWER+.15), min(origin+LOCAL_TRAVEL, UPPER+PENETRATION_LIMIT)


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('K20 contact spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('K20 contact speed exceeds .5rad/s')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B speed inside30mrad of a face exceeds .20rad/s')


position_bounds = physical_bounds
check_sample = physical_sample


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    gap = UPPER-positions[2]
    end = displacement(DURATION, gap)
    bounds = {a: physical_bounds(a, q) for a, q in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=gap, upper_clearance=gap, duration=DURATION,
                spatial_bounds=bounds, commanded_C_extrema=[-(gap+.060), end],
                first_plateau=-(gap+.045), second_plateau=-(gap+.060),
                nominal_command_speed_max=max(1.875*(gap+.045)/11., .03),
                local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                final_ramp=[25.5, 26.], source_direction_C=1,
                intended_final_direction_A_B=-1, contact_proven=False,
                free_proven=False, actual_motion_proven=False,
                target_excursion_is_not_actual_travel=True, hardware_admission=False)
