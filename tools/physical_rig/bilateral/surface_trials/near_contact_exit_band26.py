"""Finite negative C withdrawal from the lower face; no hardware admission.

Retains the current contact family's physical guards and P82/D1638 codes.
Entry covers the existing 0 to .030 rad near-face band. The .260 rad
reference excursion does not prove any achieved clearance. Actual travel,
penetration, speed and force guards are unchanged; old narrower module remains.
"""
from negative_two_plateau_cycle26 import (
    LOWER, UPPER, POSITION_BIN, finite, physical_bounds, physical_sample,
    physical_entry, LOCAL_TRAVEL, TRAVEL, PENETRATION_LIMIT, P_CODE, D_CODE,
)
from free_speed_sweep import integrated_edge

DURATION = 26.
ENTRY_MIN, ENTRY_MAX = 0., .030
FACE = 'near_contact_exit_band26'
PROTOCOL = 'fixed_near_contact_exit_band26_v1'
C_RELEASE_DIRECTION = -1
PHASES = (0., 1., 3., 23., 25., 26.)
MOTION_WINDOWS = ((3., 23., -.01), (25., 26., -.02))
PLATEAU_WINDOWS = ()
NOMINAL_SPEED_MAX = .02
position_bounds = physical_bounds
check_sample = physical_sample


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN <= clearance <= ENTRY_MAX:
        raise ValueError('Measured lower-face clearance must be 0 to .030 rad')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite 26 second withdrawal')
    if t <= 1.:
        return 0.
    if t <= 3.:
        return -.02 * integrated_edge((t - 1.) / 2.)
    if t <= 23.:
        return -.01 - .01 * (t - 3.)
    if t <= 25.:
        u = (t - 23.) / 2.
        return -.21 - .02 * u - .02 * integrated_edge(u)
    return -.24 - .02 * (t - 25.)


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    return D_CODE


def target_at(index, anchor, clearance):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native position range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2] - LOWER
    valid_clearance(clearance)
    if .260 + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Withdrawal lacks local reference headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[-.260, 0.],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  source_damping_codes=[D_CODE], source_direction_C=-1,
                  intended_final_direction_A_B=1,
                  local_penetration_limit=PENETRATION_LIMIT,
                  contact_proven=False, free_proven=False,
                  actual_motion_proven=False, hardware_admission=False,
                  target_excursion_is_not_actual_travel=True)
    return result
