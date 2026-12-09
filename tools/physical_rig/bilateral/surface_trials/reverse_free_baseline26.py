"""One finite negative-C free baseline; original P/D and zero V/FF.

The complete original local position box must remain in free space. A/B
positive motion and actual output movement still require measured evidence.
"""
from positive_departure_free26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite,
    physical_bounds, physical_sample, physical_entry,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .60
PHASES = (0., 1., 2., 10., 20., 25., 26.)
P_CODE, D_CODE = 82, 1638
ENTRY_MIN, ENTRY_MAX = LOCAL_TRAVEL + .05, UPPER - LOWER - .15
PENETRATION_LIMIT = .05
SPEED = .020
FACE = 'free_negative_c_baseline'
PROTOCOL = 'fixed_reverse_free_baseline26_v1'
C_RELEASE_DIRECTION = -1


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= ENTRY_MAX+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s and full local free-space entry required')
    if t <= 1.:
        return 0.
    if t <= 2.:
        u = t - 1.
        return -SPEED * (2.5*u**4 - 3.*u**5 + u**6)
    return -SPEED * (.5 + t - 2.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


position_bounds = physical_bounds
check_sample = physical_sample


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER-positions[2]
    end = displacement(DURATION, clearance)
    result.update(clearance=clearance, upper_clearance=clearance,
                  lower_clearance=positions[2]-LOWER, duration=DURATION,
                  commanded_C_extrema=[end, 0.], nominal_command_speed_max=SPEED,
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=-1, intended_direction_A_B=1,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  requested_feedforward_extrema=[0., 0.],
                  minimum_upper_clearance_in_local_box=clearance-LOCAL_TRAVEL,
                  target_excursion_is_not_actual_travel=True)
    return result
