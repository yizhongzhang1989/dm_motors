"""One finite free approach before local contact, with no motor I/O.

Retains the qualified first and final legs of the 0.05 rad/s input. The
intervening reverse/forward pair is removed because this task is positioning.
The measured B boundary still clips at the original 0.15 rad surface reserve;
the reference trajectory is not an assertion about actual B displacement.
"""
from free_leader_bidirectional005_clipped import (
    LOWER, UPPER, POSITION_BIN, TRAVEL, LOCAL_TRAVEL, RESERVE,
    P_CODE, D_CODE, DURATION, finite, physical_bounds, physical_sample,
    physical_entry as prior_physical_entry,
)
from free_bidirectional_005 import EDGE, FINAL_START, FINAL_RATE
from free_speed_sweep import integrated_edge, leg_position

FACE = 'free_positive_approach26'
PROTOCOL = 'fixed_free_positive_approach26_v1'
C_RELEASE_DIRECTION = -1
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -.33125, 0.
NOMINAL_SPEED_MAX = .05
PHASES = (0., 1., 7., 25., 26.)
PLATEAU_WINDOWS = ((8., 24.),)
MOTION_WINDOWS = ((1.5, 6.5, -.05), (25.5, 26., -.05))
position_bounds = physical_bounds
check_sample = physical_sample


def valid_clearance(clearance):
    if (not finite(clearance) or
            clearance < -MIN_DISPLACEMENT + RESERVE + POSITION_BIN):
        raise ValueError('Command excursion plus original free reserve unavailable')


def physical_entry(positions):
    result = prior_physical_entry(positions)
    valid_clearance(UPPER - positions[2])
    return result


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER - positions[2]
    result.update(clearance=clearance, upper_clearance=clearance, duration=DURATION,
                  commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  free_surface_reserve=RESERVE, release_face=FACE,
                  source_direction_C=-1, intended_direction_A_B=1,
                  purpose='One positioning input before a separately bound contact task',
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite 26 second input')
    result = leg_position(t - 1., 6., -.05)
    elapsed = t - FINAL_START
    if elapsed > 0:
        result += FINAL_RATE * (EDGE * integrated_edge(elapsed / EDGE)
                               if elapsed < EDGE else elapsed - EDGE / 2)
    return result


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN, velocity=0.,
                kp=(P_CODE + .5) * 500 / 4095, kd=(D_CODE + .5) * 5 / 4095,
                torque=0.)
