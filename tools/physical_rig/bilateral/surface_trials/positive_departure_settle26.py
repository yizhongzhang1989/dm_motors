"""Depart the positive face, cruise, and stop within the original .4 rad guard.

One prospective input for separation and one-way free following. It does not
prove actual motion, contact, lightness, or bidirectional performance.
"""
from positive_departure_free26 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite,
    ENTRY_MIN, ENTRY_MAX, P_CODE, D_CODE, PENETRATION_LIMIT,
    physical_bounds, physical_sample, physical_entry,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .4
SPEED = NOMINAL_SPEED_MAX = .020
C_RELEASE_DIRECTION = 1
FACE = 'positive_departure_held_free'
PROTOCOL = 'fixed_positive_departure_settle26_D2_v1'
PHASES = (0., 1., 2., 13., 18.5, 19., 20., 26.)
PLATEAU_WINDOWS = ((23., 26.),)
MOTION_WINDOWS = ((13., 18.5, 1),)
position_bounds = physical_bounds
check_sample = physical_sample


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-ENTRY_ARITHMETIC_EPSILON <= clearance
            <= ENTRY_MAX+ENTRY_ARITHMETIC_EPSILON):
        raise ValueError('Finite26s and original positive-face entry required')
    if t <= 1.:
        return 0.
    if t <= 2.:
        u = t-1.
        return SPEED*(2.5*u**4-3.*u**5+u**6)
    if t <= 19.:
        return SPEED*(.5+t-2.)
    if t <= 20.:
        u = t-19.
        return .350+SPEED*(u-2.5*u**4+3.*u**5-u**6)
    return .360


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    gap = UPPER-positions[2]
    end = displacement(DURATION, gap)
    result.update(clearance=gap, upper_clearance=gap, duration=DURATION,
                  commanded_C_extrema=[0., end], maximum_command_excursion=end,
                  nominal_command_speed_max=SPEED, source_direction_C=1,
                  intended_direction_A_B=-1, local_penetration_limit=PENETRATION_LIMIT,
                  release_face=FACE, terminal_hold=[23., 26.],
                  free_response_window=[13., 18.5], requested_A_stroke=.110,
                  original_global_native_travel_guard=.4,
                  inherited_disabled_spatial_domain_travel=.60,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True, hardware_admission=False)
    return result
