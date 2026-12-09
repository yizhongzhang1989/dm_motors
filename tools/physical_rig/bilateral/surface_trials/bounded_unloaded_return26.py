"""One external-C measurement/return protocol; no I/O or plant prediction.

The requested position path and every observation window are inherited without
change. P246 applies to all burden windows. A fixed quintic gain transition at
18..18.5s restores P82 before the existing 19s setup return. Position requests
are governed separately against fresh native feedback, with a .65Nm working
bound and the independent original .70Nm admission guard.
"""
import math
import free_burden_start_reverse26 as original
from free_burden_start_reverse26 import (
    DURATION, D_CODE, POSITION_BIN, LOWER, UPPER, BURDEN_WINDOWS,
    PRECONDITION_WINDOWS, FINAL_REST_WINDOW, PASSIVE_OBSERVATION_WINDOWS,
    MIN_DISPLACEMENT, MAX_DISPLACEMENT, NOMINAL_SPEED_MAX, LEGS,
    displacement, valid_clearance, physical_bounds, physical_sample,
)

PROFILE_ID = 'bounded_p246_to_p82_free_start_reverse26_v1'
PROTOCOL = 'fixed_bounded_free_burden_return26_v1'
FACE = 'bounded_free_burden_return26'
P_CODE = 246
RETURN_P_CODE = 82
GAIN_TRANSITION = (18., 18.5)
position_bounds, check_sample = physical_bounds, physical_sample


def gain_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact 500Hz/26s source index required')
    if index <= 9000:
        return P_CODE
    if index >= 9250:
        return RETURN_P_CODE
    u = (index-9000)/250.
    smooth = u*u*u*(10.+u*(-15.+6.*u))
    return int(math.floor(P_CODE-(P_CODE-RETURN_P_CODE)*smooth+.5))


def target_at(index, anchor, clearance):
    target = original.target_at(index, anchor, clearance)
    target['kp'] = (gain_code(index)+.5)*500/4095
    return target


def entry(positions):
    result = original.entry(positions)
    result.update(profile_id=PROFILE_ID, source_gain_schedule=dict(
        measurement_code=P_CODE, return_code=RETURN_P_CODE,
        quintic_transition_s=list(GAIN_TRANSITION)),
        source_position_projection='nearest_feasible_native_code_in_measured_requested_segment',
        actual_pose_return_proven=False)
    return result
