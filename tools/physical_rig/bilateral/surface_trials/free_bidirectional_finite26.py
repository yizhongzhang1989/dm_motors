"""Mirrored finite free-speed input; fixture gains do not set AB damping.

Use the installed lower-face-side free workspace without repositioning. The
asymmetric measured-pose envelope reserves .15 rad from each surface and
covers the complete bidirectional input, including its moving final release.
No I/O or hardware admission is provided here.
"""
import free_speed_sweep as base
from free_speed_sweep import POSITION_BIN, LOWER, UPPER, finite

DURATION = 26.
TRAVEL = .125
INWARD_TRAVEL = .100
RESERVE = .15
P_CODE, D_CODE = 82, 1638
PROTOCOL = 'fixed_free_bidirectional_finite26_v1'
FACE = 'free_bidirectional_finite26'
PHASES = base.PHASES
PLATEAU_WINDOWS = base.PLATEAU_WINDOWS
# Direction is the intended A/B displacement; C moves in the opposite direction.
MOTION_WINDOWS = ((1.5, 4.5, .02), (6.5, 9.5, -.02),
                  (11.5, 12.2, .05), (14., 14.7, -.05),
                  (16.35, 16.65, .1), (18.35, 18.65, -.1))
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = .1


def displacement(t, clearance=None):
    return -base.displacement(t)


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
        raise ValueError('Free trajectory position envelope exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original global speed limit exceeded')


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(q) for q in positions.values()):
        raise ValueError('Three finite actual positions required')
    if not LOWER + RESERVE + INWARD_TRAVEL + POSITION_BIN <= positions[2] <= UPPER - RESERVE - TRAVEL - POSITION_BIN:
        raise ValueError('Free entry lacks full asymmetric stroke and surface reserve')
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5 + POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5 - POSITION_BIN:
            raise ValueError('Native A/C headroom unavailable')
    return dict(spatial_bounds=bounds, hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    result.update(clearance=positions[2]-LOWER, duration=DURATION,
                  commanded_C_extrema=[-.075, .04375],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  release_face=FACE, source_direction_C=C_RELEASE_DIRECTION,
                  intended_final_direction_A_B=-1,
                  free_surface_reserve=RESERVE, source_damping_codes=[D_CODE],
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result


position_bounds = physical_bounds
check_sample = physical_sample
