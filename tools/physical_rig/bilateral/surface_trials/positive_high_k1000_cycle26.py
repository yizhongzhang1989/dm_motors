"""K1000 screening from the current separated pose; no motor I/O.

Reference loading is not achieved load or proof of contact. Two four-second
reference holds leave seven seconds for departure.
Original AB563 physical bounds remain unchanged. Holds characterize finite
response at tau1.5; they do not guarantee static settling or stiffness accuracy.
"""
from positive_two_plateau_cycle26 import (
    LOWER, UPPER, POSITION_BIN, finite, smooth, integrated_edge,
    physical_bounds, physical_sample, physical_entry, P_CODE, D_CODE,
    PENETRATION_LIMIT, LOCAL_TRAVEL, TRAVEL,
)

DURATION = 26.
ENTRY_MIN, ENTRY_MAX = .20, .24
FIRST_EXTRA, SECOND_EXTRA = .065, .070
WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED = 19., .5, .05
PHASES = (0., 1., 9., 13., 15., 19., 19.5, 26.)
PLATEAU_WINDOWS = ((10.5, 13.), (16.5, 19.))
MOTION_WINDOWS = ((24., 25.5, .05),)
FACE = 'positive_high_k1000_cycle26'
PROTOCOL = 'fixed_positive_high_k1000_cycle26_v1'
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = 1.875 * (ENTRY_MAX + FIRST_EXTRA) / 8.
position_bounds = physical_bounds
check_sample = physical_sample


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN <= clearance <= ENTRY_MAX:
        raise ValueError('Current separated entry requires .20 to .24 rad clearance')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite 26 second cycle')
    first = clearance + FIRST_EXTRA
    second = clearance + SECOND_EXTRA
    if t <= 9.:
        return -first * smooth((t - 1.) / 8.)
    if t <= 13.:
        return -first
    if t <= 15.:
        return -(first + (SECOND_EXTRA - FIRST_EXTRA) * smooth((t - 13.) / 2.))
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
                  second_plateau=low,
                  nominal_command_speed_max=max(1.875 * (clearance + FIRST_EXTRA) / 8., .05),
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=1, intended_final_direction_A_B=-1,
                  entry_scope='Separated entry; actual free evidence still required',
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
