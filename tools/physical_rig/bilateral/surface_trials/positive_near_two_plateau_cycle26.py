"""Finite two-level contact from a near, separated entry; no motor I/O.

The initial pose lies in the controller's transition region, so it cannot
qualify free-space performance. A separate native/output separation witness is
required. Runtime travel, speed and penetration bounds retain the AB563 limits.
"""
from positive_two_plateau_cycle26 import (
    LOWER, UPPER, POSITION_BIN, finite, smooth, integrated_edge,
    physical_bounds, physical_sample, physical_entry, P_CODE, D_CODE,
    PENETRATION_LIMIT, LOCAL_TRAVEL, TRAVEL,
)

DURATION = 26.
ENTRY_MIN, ENTRY_MAX = .02, .04
FIRST_EXTRA, SECOND_EXTRA = .050, .065
WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED = 18., .5, .05
PHASES = (0., 1., 8., 12., 14., 18., 18.5, 26.)
PLATEAU_WINDOWS = ((9., 12.), (15., 18.))
MOTION_WINDOWS = ((24., 25.5, .05),)
FACE = 'positive_near_two_plateau_cycle26'
PROTOCOL = 'fixed_positive_near_two_plateau_cycle26_v1'
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = .05
position_bounds = physical_bounds
check_sample = physical_sample


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN <= clearance <= ENTRY_MAX:
        raise ValueError('Near separated entry requires .02 to .04 rad mapped clearance')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite 26 second cycle')
    first = clearance + FIRST_EXTRA
    second = clearance + SECOND_EXTRA
    if t <= 8.:
        return -first * smooth((t - 1.) / 7.)
    if t <= 12.:
        return -first
    if t <= 14.:
        return -(first + (SECOND_EXTRA - FIRST_EXTRA) * smooth((t - 12.) / 2.))
    if t <= WITHDRAW_START:
        return -second
    elapsed = t - WITHDRAW_START
    travel = (WITHDRAW_EDGE * integrated_edge(elapsed / WITHDRAW_EDGE)
              if elapsed < WITHDRAW_EDGE else elapsed - WITHDRAW_EDGE / 2)
    return -second + WITHDRAW_SPEED * travel


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native position range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN, velocity=0.,
                kp=(P_CODE + .5) * 500 / 4095, kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER - positions[2]
    valid_clearance(clearance)
    low = -(clearance + SECOND_EXTRA)
    high = max(0., displacement(DURATION, clearance))
    if max(abs(low), abs(high)) + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Command excursion lacks local headroom')
    result.update(clearance=clearance, upper_clearance=clearance, duration=DURATION,
                  commanded_C_extrema=[low, high], first_plateau=-(clearance + FIRST_EXTRA),
                  second_plateau=low, nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=1, intended_final_direction_A_B=-1,
                  entry_scope='Near separated entry; no full free-controller-branch claim',
                  separate_native_output_separation_required=True,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
