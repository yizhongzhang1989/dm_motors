"""Existing near-entry geometry with the fixed, exercised C damping 2.0.

The 0.4 rad physical envelope, 0.15 rad surface reserve, reference trajectory,
and speed guard remain unchanged. Only the native anchor is rebound per trial.
"""
from free_leader_near_cruise26 import (
    LOWER, UPPER, POSITION_BIN, finite, DURATION, TRAVEL, LOCAL_TRAVEL,
    PHASES, P_CODE, REFERENCE_TRAVEL, REFERENCE_SPEED,
    ENTRY_UPPER_CLEARANCE, physical_bounds, physical_sample,
    position_bounds, check_sample, displacement,
    target_at as original_target_at, entry as original_entry,
    MIN_DISPLACEMENT, MAX_DISPLACEMENT, NOMINAL_SPEED_MAX,
    C_RELEASE_DIRECTION, MOTION_WINDOWS, PLATEAU_WINDOWS, HELD_WINDOW,
)

D_CODE = 1638
FACE = 'free_leader_near_cruise_D2'
PROTOCOL = 'fixed_free_leader_near_cruise_D2_26_v1'


def target_at(index, anchor, clearance):
    target = original_target_at(index, anchor, clearance)
    target['kd'] = (D_CODE + .5) * 5 / 4095
    return target


def entry(positions):
    result = original_entry(positions)
    result['release_face'] = FACE
    return result
