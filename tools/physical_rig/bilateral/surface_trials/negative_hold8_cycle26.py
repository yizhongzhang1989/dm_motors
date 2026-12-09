"""Prospective lower-face contact with an eight-second hold; no motor I/O.

This measures contact convergence and release at a selected stiffness. A single
load plateau cannot identify a stiffness slope. Preserve the existing local
contact geometry, live limits, 26-second endpoint and moving departure.
"""
import negative_two_plateau_cycle26 as geometry
from positive_two_plateau_cycle26 import smooth
from free_speed_sweep import integrated_edge, finite, POSITION_BIN

DURATION = 26.
FIRST_START, HOLD_START, WITHDRAW_START = 1., 10., 18.
FIRST_EXTRA = .050
WITHDRAW_EDGE, WITHDRAW_SPEED = .5, .05
P_CODE, LOADING_D_CODE, BRAKING_D_CODE = 82, 164, 1638
PROTOCOL = 'fixed_negative_hold8_cycle26_v1'
FACE = 'negative_hold8_cycle26'
C_RELEASE_DIRECTION = -1
PHASES = (0., FIRST_START, HOLD_START, WITHDRAW_START, 18.5, 26.)
PLATEAU_WINDOWS = ((10.5, 18.),)
MOTION_WINDOWS = ((24., 25.5, .05),)
LOWER, UPPER = geometry.LOWER, geometry.UPPER
LOCAL_TRAVEL = TRAVEL = geometry.LOCAL_TRAVEL
PENETRATION_LIMIT = geometry.PENETRATION_LIMIT
ENTRY_MIN, ENTRY_MAX = geometry.ENTRY_MIN, geometry.ENTRY_MAX
NOMINAL_SPEED_MAX = max(1.875 * (ENTRY_MAX + FIRST_EXTRA) / 9., .05)
physical_bounds = geometry.physical_bounds
position_bounds = physical_bounds
physical_sample = geometry.physical_sample
check_sample = physical_sample
physical_entry = geometry.physical_entry
valid_clearance = geometry.valid_clearance


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite contact hold input')
    first = clearance + FIRST_EXTRA
    if t <= HOLD_START:
        return first * smooth((t - FIRST_START) / (HOLD_START - FIRST_START))
    if t <= WITHDRAW_START:
        return first
    elapsed = t - WITHDRAW_START
    travel = (WITHDRAW_EDGE * integrated_edge(elapsed / WITHDRAW_EDGE)
              if elapsed < WITHDRAW_EDGE else elapsed - WITHDRAW_EDGE / 2.)
    return first - WITHDRAW_SPEED * travel


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    fraction = smooth((index / 500. - WITHDRAW_START) / WITHDRAW_EDGE)
    return LOADING_D_CODE + round((BRAKING_D_CODE - LOADING_D_CODE) * fraction)


def target_at(index, anchor, clearance):
    code_d = damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(code_d + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2] - LOWER
    valid_clearance(clearance)
    first = clearance + FIRST_EXTRA
    end = displacement(DURATION, clearance)
    if max(abs(first), abs(end)) + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Command excursion lacks local headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[min(0., end), first],
                  first_plateau=first, hold_duration=8.,
                  nominal_command_speed_max=max(1.875 * first / 9., .05),
                  source_direction_C=-1, intended_final_direction_A_B=1,
                  local_penetration_limit=PENETRATION_LIMIT,
                  source_damping_codes=[LOADING_D_CODE, BRAKING_D_CODE],
                  damping_transition_s=[WITHDRAW_START, WITHDRAW_START + WITHDRAW_EDGE],
                  stiffness_slope_identifiable=False, hardware_admission=False,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
