"""Same finite long free trajectory, with C loader damping code 1638.

This changes only the loading apparatus. Main A/B gains, geometry and all
effort limits remain unchanged. No motor I/O or hardware admission here.
"""
from free_long_slow import (
    POSITION_BIN, LOWER, UPPER, P_CODE, DURATION, TRAVEL, RESERVE, EDGE,
    LEGS, FINAL_START, FINAL_RATE, PHASES, MOTION_WINDOWS, PLATEAU_WINDOWS,
    FINAL_CLEARANCE_WINDOW, MIN_FREE_CLEARANCE, MOVING_RELEASE_WINDOW,
    MIN_DISPLACEMENT, MAX_DISPLACEMENT, NOMINAL_SPEED_MAX,
    displacement, position_bounds, check_position, entry,
    target_at as baseline_target,
)

D_CODE = 1638


def target_at(index, anchor):
    target = baseline_target(index, anchor)
    target['kd'] = (D_CODE + .5) * 5 / 4095
    return target
