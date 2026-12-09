"""Finite negative A/B free positioning step toward the other installed face.

No I/O. Preserve the original .4 rad local box, .15 rad free reserve and
qualified 26-second source phases. A shortened terminal input is declared
from measured lower clearance; nominal reference progress is not actual B motion.
"""
from free_leader_bidirectional005_clipped import (
    LOWER, UPPER, POSITION_BIN, TRAVEL, LOCAL_TRAVEL, RESERVE,
    P_CODE, D_CODE, DURATION, finite, physical_bounds, physical_sample,
    physical_entry,
)
from free_positive_approach26 import displacement as original_displacement

FACE = 'free_negative_approach26'
PROTOCOL = 'fixed_free_negative_approach26_v1'
C_RELEASE_DIRECTION = 1
NOMINAL_EXCURSION = .33125
NOMINAL_SPEED_MAX = .05
PHASES = (0., 1., 7., 25., 26.)
PLATEAU_WINDOWS = ((8., 24.),)
MOTION_WINDOWS = ((1.5, 6.5, .05), (25.5, 26., .05))
position_bounds = physical_bounds
check_sample = physical_sample


def excursion(clearance):
    if not finite(clearance) or clearance <= .35:
        raise ValueError('Route already in terminal corridor or lower clearance invalid')
    result = min(NOMINAL_EXCURSION, clearance - .20 - POSITION_BIN)
    if not 0 < result < LOCAL_TRAVEL - POSITION_BIN:
        raise ValueError('No bounded source excursion')
    return result


def displacement(t, clearance):
    amplitude = excursion(clearance)
    # The original displacement's clearance argument only checks its reference
    # excursion plus reserve. Reflect the waveform, not the physical geometry.
    return -original_displacement(t, NOMINAL_EXCURSION + RESERVE + 2*POSITION_BIN) * amplitude / NOMINAL_EXCURSION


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
    clearance = positions[2] - LOWER
    amplitude = excursion(clearance)
    if clearance-amplitude-POSITION_BIN < RESERVE:
        raise ValueError('Source plan lacks original free reserve')
    result.update(clearance=clearance, lower_clearance=clearance,
                  upper_clearance=UPPER-positions[2], duration=DURATION,
                  commanded_C_extrema=[0., amplitude], source_scale=amplitude/NOMINAL_EXCURSION,
                  nominal_command_speed_max=NOMINAL_SPEED_MAX*amplitude/NOMINAL_EXCURSION,
                  free_surface_reserve=RESERVE, release_face=FACE,
                  source_direction_C=1, intended_direction_A_B=-1,
                  terminal_plan_shortened=amplitude<NOMINAL_EXCURSION,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
