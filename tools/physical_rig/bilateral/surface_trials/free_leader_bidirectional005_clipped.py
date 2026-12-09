"""Existing005 mirror with an explicitly clipped positive-side free boundary.

The static waveform and all physical limits are unchanged. Entry no longer
requires unused positive travel to fit a symmetric box; the actual positive
boundary remains the intersection with the original150mrad surface reserve.
"""
from free_leader_bidirectional005_mirror import (
    LOWER, UPPER, POSITION_BIN, finite, TRAVEL, LOCAL_TRAVEL, RESERVE,
    PHASES, PLATEAU_WINDOWS, MOTION_WINDOWS, NOMINAL_SPEED_MAX,
    P_CODE, D_CODE, DURATION, MIN_DISPLACEMENT, MAX_DISPLACEMENT,
    C_RELEASE_DIRECTION, physical_bounds, physical_sample,
    physical_entry as original_physical_entry,
)
from free_bidirectional_005 import displacement as original_displacement

FACE = 'free_bidirectional005_clipped_positive'
PROTOCOL = 'fixed_free_bidirectional005_clipped_v1'
position_bounds = physical_bounds
check_sample = physical_sample


def valid_clearance(clearance):
    if (not finite(clearance) or not RESERVE+POSITION_BIN <= clearance
            <= UPPER-LOWER-TRAVEL-RESERVE-POSITION_BIN):
        raise ValueError('Bound clipped free entry and full negative reserve required')


def physical_entry(positions):
    result = original_physical_entry(positions)
    valid_clearance(UPPER-positions[2])
    return result


def entry(positions):
    result = physical_entry(positions)
    clearance = UPPER-positions[2]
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
    return -original_displacement(t)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite500Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)
