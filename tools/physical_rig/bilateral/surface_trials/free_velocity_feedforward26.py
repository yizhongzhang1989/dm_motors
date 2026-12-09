"""Finite C reference feedforward experiment; no hardware admission.

The relative position plan is unchanged from positive_departure_free26.
Entry is explicitly in free space. No friction estimate or feedback-derived
velocity is used in the additional source request.
"""
from positive_departure_free26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite,
    physical_bounds, physical_sample, physical_entry,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .60
PHASES = (0., 1., 2., 10., 20., 25., 26.)
P_CODE, D_CODE = 82, 1638
ENTRY_MIN, ENTRY_MAX = .05, UPPER - LOWER - .15
PENETRATION_LIMIT = .05
SPEED = .020
FACE = 'free_positive_c_velocity_feedforward'
PROTOCOL = 'fixed_free_velocity_feedforward26_v1'


def _validate(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= ENTRY_MAX+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s and explicit free-space entry required')


def displacement(t, clearance):
    _validate(t, clearance)
    if t <= 1.:
        return 0.
    if t <= 2.:
        u = t - 1.
        return SPEED * (2.5*u**4 - 3.*u**5 + u**6)
    return SPEED * (.5 + t - 2.)


def reference_velocity(t, clearance):
    _validate(t, clearance)
    if t <= 1.:
        return 0.
    if t <= 2.:
        u = t - 1.
        return SPEED * (10*u**3 - 15*u**4 + 6*u**5)
    return SPEED


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    t = index/500.
    code = anchor + round(displacement(t, clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095,
                torque=(D_CODE*5/4095)*reference_velocity(t, clearance))


position_bounds = physical_bounds
check_sample = physical_sample


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER-positions[2]
    end = displacement(DURATION, clearance)
    result.update(clearance=clearance, upper_clearance=clearance,
                  lower_clearance=positions[2]-LOWER, duration=DURATION,
                  commanded_C_extrema=[0., end], nominal_command_speed_max=SPEED,
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=1, intended_direction_A_B=-1,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  requested_feedforward_extrema=[0., D_CODE*5/4095*SPEED],
                  target_excursion_is_not_actual_travel=True)
    return result
