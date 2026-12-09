"""Previously reviewed K20 two-load contact shape with fixed C damping 2.0.

Actual contact, both load levels, free departure and release must be measured.
This module only defines the finite input and its original physical guards.
"""
from positive_k20_two_load_departure26_v2 import (
    LOWER, UPPER, POSITION_BIN, ENTRY_ARITHMETIC_EPSILON, finite, smooth,
    DURATION, TRAVEL, LOCAL_TRAVEL, ENTRY_MIN, ENTRY_MAX, P_CODE,
    PENETRATION_LIMIT, PHASES, PLATEAU_WINDOWS, MOTION_WINDOWS, FACE,
    C_RELEASE_DIRECTION, displacement, physical_bounds, physical_sample,
    position_bounds, check_sample, entry, target_at as original_target_at,
)

D_CODE = 1638
PROTOCOL = 'fixed_positive_k20_two_load_departure26_D2_v1'
NOMINAL_SPEED_MAX = max(1.875 * (ENTRY_MAX + .045) / 11., .03)


def target_at(index, anchor, clearance):
    target = original_target_at(index, anchor, clearance)
    target['kd'] = (D_CODE + .5) * 5 / 4095
    return target
