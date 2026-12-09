"""One fixed loader-damping restoration on the existing positioning waveform.

Only C's encoded damping changes from 164 to 1638. Geometry, duration,
reference motion, and physical guards come from the original cruise.
This positioning input provides no contact or lightness qualification.
"""
from free_leader_cruise26 import (
    LOWER, UPPER, POSITION_BIN, finite, DURATION, TRAVEL, LOCAL_TRAVEL,
    PHASES, P_CODE, REFERENCE_TRAVEL, REFERENCE_SPEED,
    physical_bounds, physical_sample, position_bounds, check_sample,
    displacement, target_at as original_target_at, entry as original_entry,
    MIN_DISPLACEMENT, MAX_DISPLACEMENT, NOMINAL_SPEED_MAX,
    C_RELEASE_DIRECTION, MOTION_WINDOWS, PLATEAU_WINDOWS, HELD_WINDOW,
)

D_CODE = 1638
FACE = 'free_leader_cruise_D2'
PROTOCOL = 'fixed_free_leader_cruise_D2_26_v1'


def target_at(index, anchor, clearance):
    target = original_target_at(index, anchor, clearance)
    target['kd'] = (D_CODE + .5) * 5 / 4095
    return target


def entry(positions):
    result = original_entry(positions)
    result['release_face'] = FACE
    return result
