"""Finite free-space mechanical comparison with two long opposite input legs.

The command first travels away from the lower surface, then returns toward its
entry. The measured envelope retains a 0.15 rad surface reserve. Actual motion,
matching to a later coupled trial, and lightness require separate evidence.
"""
import free_longstroke_finite26 as base
from free_speed_sweep import leg_position, integrated_edge, finite, POSITION_BIN

DURATION = 26.
LOWER, UPPER = base.LOWER, base.UPPER
P_CODE, D_CODE = 82, 1638
TRAVEL, INWARD_TRAVEL, RESERVE = .215, .040, .15
FIRST_START, FIRST_DURATION, RATE = 1., 9., .02
SECOND_START, EDGE = 16., .25
PROTOCOL = 'fixed_free_outward_return26_v1'
FACE = 'free_outward_return26'
PHASES = (0., 1., 1.25, 9.75, 10., 16., 16.25, 26.)
PLATEAU_WINDOWS = ((11., 13.), (14., 15.))
MOTION_WINDOWS = ((1.5, 9.5, .02), (16.5, 25.5, -.02))
SETTLED_MOTION_WINDOWS = ((3.5, 9.5, .02), (21., 25.5, -.02))
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = RATE


def displacement(t, clearance=None):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite free comparison input')
    first = -leg_position(t - FIRST_START, FIRST_DURATION, RATE)
    elapsed = max(0., t - SECOND_START)
    second = RATE * (EDGE * integrated_edge(elapsed / EDGE)
                     if elapsed < EDGE else elapsed - EDGE / 2.)
    return first + second


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    return D_CODE


def target_at(index, anchor, clearance=None):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500.) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Known axis and finite origin required')
    if axis == 3:
        return origin - TRAVEL, origin + INWARD_TRAVEL
    lo, hi = origin - INWARD_TRAVEL, origin + TRAVEL
    return (max(lo, LOWER + RESERVE), min(hi, UPPER - RESERVE)) if axis == 2 else (lo, hi)


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Free comparison position envelope exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original global speed limit exceeded')


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(q) for q in positions.values()):
        raise ValueError('Three finite actual positions required')
    if not LOWER + RESERVE + INWARD_TRAVEL + POSITION_BIN <= positions[2] <= UPPER - RESERVE - TRAVEL - POSITION_BIN:
        raise ValueError('Free entry lacks complete stroke and surface reserve')
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5 + POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5 - POSITION_BIN:
            raise ValueError('Native A/C headroom unavailable')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    result.update(clearance=positions[2] - LOWER, duration=DURATION,
                  commanded_C_extrema=[-.175, .0225],
                  nominal_command_speed_max=RATE, release_face=FACE,
                  source_direction_C=1, intended_final_direction_A_B=-1,
                  free_surface_reserve=RESERVE, source_damping_codes=[D_CODE],
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result


position_bounds = physical_bounds
check_sample = physical_sample
