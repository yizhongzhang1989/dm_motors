"""One reverse free-space input with the existing gains and26s timing."""
from free_departure_settle26 import (
    LOWER, UPPER, POSITION_BIN, finite, P_CODE, D_CODE, SPEED,
    DURATION, PHASES, PLATEAU_WINDOWS, TRAVEL, LOCAL_TRAVEL,
    NOMINAL_SPEED_MAX, MIN_CLEARANCE, PENETRATION_LIMIT,
    physical_bounds, physical_sample, physical_entry,
    displacement as forward_displacement, entry as forward_entry,
)

C_RELEASE_DIRECTION = -1
FACE = 'reverse_free_held_free'
PROTOCOL = 'fixed_reverse_free_settle26_D2_v1'
MOTION_WINDOWS = ((13., 18.5, -1),)
position_bounds = physical_bounds
check_sample = physical_sample


def displacement(t, clearance):
    return -forward_displacement(t, clearance)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = forward_entry(positions)
    if UPPER-positions[2] < .360+MIN_CLEARANCE+2*POSITION_BIN:
        raise ValueError('Reverse source lacks prospective both-face free reserve')
    result.update(commanded_C_extrema=[-.360, 0.], source_direction_C=-1,
                  intended_direction_A_B=1, release_face=FACE)
    return result
