"""Finite free-space stroke from the current pose away from the positive face.

C moves positive; A/B move negative. This is a source plan and an explicit
prospective geometry, not proof of contact, actual speed or safe stopping.
"""
from contact_k200_load26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .60
PHASES = (0., 1., 2., 10., 20., 25., 26.)
P_CODE, D_CODE = 82, 1638
ENTRY_MIN, ENTRY_MAX = .10, 1.0
PENETRATION_LIMIT = .05
SPEED = .020
FACE = 'negative_free_motion'
PROTOCOL = 'fixed_negative_free_motion26_v1'


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= ENTRY_MAX+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s and free-space entry .10..1.0rad below positive face required')
    if t <= 1.:
        return 0.
    if t <= 2.:
        u = t - 1.
        return SPEED * (2.5*u**4 - 3.*u**5 + u**6)
    return SPEED * (.5 + t - 2.)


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
        raise ValueError('Finite origin and known axis required')
    if axis in (1, 3):
        return origin-LOCAL_TRAVEL, origin+LOCAL_TRAVEL
    return max(origin-LOCAL_TRAVEL, LOWER+.15), min(origin+LOCAL_TRAVEL, UPPER+PENETRATION_LIMIT)


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Departure spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Departure speed exceeds .5rad/s')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B speed inside30mrad of either face exceeds .20rad/s')


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    """Frozen geometry for disabled recovery; need not still be at the face."""
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    bounds = {axis: physical_bounds(axis, value) for axis, value in positions.items()}
    for axis in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[axis][0] < bounds[axis][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    if not LOWER+.15+POSITION_BIN <= positions[2] <= UPPER+PENETRATION_LIMIT-POSITION_BIN:
        raise ValueError('B frozen geometry lacks original face/depth reserve')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    if positions[2]-LOCAL_TRAVEL < LOWER+.15:
        raise ValueError("Free stroke would exhaust lower-face reserve")
    clearance = UPPER-positions[2]
    end = displacement(DURATION, clearance)
    result.update(clearance=clearance, upper_clearance=clearance, duration=DURATION,
                  commanded_C_extrema=[0., end], nominal_command_speed_max=SPEED,
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=1, intended_direction_A_B=-1,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
