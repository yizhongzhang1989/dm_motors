"""Same lower-face eight-second hold with fixed loader damping code 1638.

AB584 stopped on slave encoded speed during the free approach with C D164.
This prospective input retains the geometry, timing and AB parameters, using
the higher loader damping that completed AB583. It does not predict closed-loop
stability, qualify contact, change AB damping, or authorize motor I/O.
"""
import negative_hold8_cycle26 as baseline
from negative_hold8_cycle26 import (
    DURATION, FIRST_START, HOLD_START, WITHDRAW_START, FIRST_EXTRA,
    WITHDRAW_EDGE, WITHDRAW_SPEED, P_CODE, POSITION_BIN, LOWER, UPPER,
    LOCAL_TRAVEL, TRAVEL, PENETRATION_LIMIT, ENTRY_MIN, ENTRY_MAX,
    NOMINAL_SPEED_MAX, PHASES, PLATEAU_WINDOWS, MOTION_WINDOWS,
    C_RELEASE_DIRECTION, physical_bounds, position_bounds, physical_sample,
    check_sample, physical_entry, valid_clearance, displacement,
)

D_CODE = 1638
PROTOCOL = 'fixed_negative_hold8_damped_cycle26_v1'
FACE = 'negative_hold8_damped_cycle26'


def damping_code(index):
    baseline.damping_code(index)
    return D_CODE


def target_at(index, anchor, clearance):
    value = baseline.target_at(index, anchor, clearance)
    value['kd'] = (damping_code(index) + .5) * 5 / 4095
    return value


def entry(positions):
    result = baseline.entry(positions)
    result.update(release_face=FACE, source_damping_codes=[D_CODE],
                  damping_transition_s=None, hardware_admission=False)
    return result
