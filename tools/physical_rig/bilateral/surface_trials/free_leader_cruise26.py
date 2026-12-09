"""Existing positive cruise waveform with explicit current Leader task metadata."""
from free_upper_cruise26 import (
    LOWER, UPPER, POSITION_BIN, finite, DURATION, TRAVEL, LOCAL_TRAVEL,
    PHASES, P_CODE, D_CODE, REFERENCE_TRAVEL, REFERENCE_SPEED,
    physical_bounds, physical_sample, position_bounds, check_sample,
    displacement, target_at, entry as original_entry,
)
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -REFERENCE_TRAVEL, 0.
NOMINAL_SPEED_MAX = REFERENCE_SPEED
C_RELEASE_DIRECTION = -1
MOTION_WINDOWS = ((5.,19.,-REFERENCE_SPEED),)
PLATEAU_WINDOWS = ((23.,24.),(24.,25.))
HELD_WINDOW = (24.,26.)
FACE = 'free_leader_cruise'
PROTOCOL = 'fixed_free_leader_cruise26_v1'


def entry(positions):
    result=original_entry(positions)
    result.update(release_face=FACE,source_direction_C=C_RELEASE_DIRECTION,
                  intended_direction_A_B=1,contact_proven=False,
                  held_free_positioning_only=True)
    return result
