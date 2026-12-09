"""Finite mirrored return through the same free-space corridor; no motor I/O.

The waveform, gains, native guards and26s endpoint are retained. This helper
reverses C's input so the next run can revisit the preceding trial's postures.
Actual posture/speed matches and all motion admission remain separate.
"""
from free_leader_bidirectional005_clipped import (
    LOWER, UPPER, POSITION_BIN, TRAVEL, LOCAL_TRAVEL, RESERVE, PHASES,
    PLATEAU_WINDOWS, NOMINAL_SPEED_MAX, P_CODE, D_CODE, DURATION,
    physical_bounds, physical_sample, physical_entry as prior_physical_entry,
    valid_clearance as prior_clearance, finite,
)
from free_bidirectional_005 import displacement as original_displacement

FACE = 'free_bidirectional005_return_positive'
PROTOCOL = 'fixed_free_bidirectional005_return_v1'
C_RELEASE_DIRECTION = -1
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -.33125, 0.
MOTION_WINDOWS = ((1.5, 6.5, -.05), (8.5, 13.5, .05), (15.5, 20.5, -.05))
position_bounds = physical_bounds
check_sample = physical_sample


def valid_clearance(clearance):
    prior_clearance(clearance)
    if clearance < TRAVEL + RESERVE + POSITION_BIN:
        raise ValueError('Return requires full positive B travel plus surface reserve')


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
                  source_direction_C=C_RELEASE_DIRECTION,
                  intended_direction_A_B=-C_RELEASE_DIRECTION,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result


def displacement(t, clearance):
    valid_clearance(clearance)
    return original_displacement(t)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite500Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN, velocity=0.,
                kp=(P_CODE + .5) * 500 / 4095, kd=(D_CODE + .5) * 5 / 4095, torque=0.)
