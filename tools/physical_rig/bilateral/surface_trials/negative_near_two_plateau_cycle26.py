"""Mirror the qualified positive contact input onto the registered lower face.

The frame reflection changes approach and departure signs, not motor zeros,
travel, speed, penetration, torque, timing or evidence requirements. Reference
penetration is an input; actual contact and force removal require measurement.
"""
import positive_near_two_plateau_cycle26 as positive
from positive_near_two_plateau_cycle26 import (
    LOWER, UPPER, POSITION_BIN, finite, DURATION, LOCAL_TRAVEL, TRAVEL,
    ENTRY_MIN, ENTRY_MAX, P_CODE, D_CODE, PENETRATION_LIMIT,
    FIRST_EXTRA, SECOND_EXTRA, WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED,
    PHASES, PLATEAU_WINDOWS, NOMINAL_SPEED_MAX, valid_clearance,
)
FACE = 'negative_near_two_plateau_cycle26'
PROTOCOL = 'fixed_negative_near_two_plateau_cycle26_v1'
C_RELEASE_DIRECTION = -1
MOTION_WINDOWS = tuple((lo, hi, -speed) for lo, hi, speed in positive.MOTION_WINDOWS)


def displacement(t, clearance):
    return -positive.displacement(t, clearance)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native position range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def physical_bounds(axis, origin):
    if axis == 2:
        lo, hi = positive.physical_bounds(axis, LOWER + UPPER - origin)
        return LOWER + UPPER - hi, LOWER + UPPER - lo
    return positive.physical_bounds(axis, origin)


def physical_sample(axis, position, origin, velocity):
    if axis == 2:
        return positive.physical_sample(axis, LOWER + UPPER - position,
                                        LOWER + UPPER - origin, -velocity)
    return positive.physical_sample(axis, position, origin, velocity)


position_bounds = physical_bounds
check_sample = physical_sample


def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    positive.physical_entry({**positions, 2: LOWER + UPPER - positions[2]})
    return dict(spatial_bounds={a: physical_bounds(a, q) for a, q in positions.items()},
                hardware_admission=False)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2] - LOWER
    valid_clearance(clearance)
    first, second = clearance + FIRST_EXTRA, clearance + SECOND_EXTRA
    end = displacement(DURATION, clearance)
    if max(abs(second), abs(end)) + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Command excursion lacks local headroom')
    result.update(clearance=clearance, lower_clearance=clearance, duration=DURATION,
                  commanded_C_extrema=[min(0., end), max(second, end, 0.)],
                  first_plateau=first, second_plateau=second,
                  nominal_command_speed_max=max(1.875 * first / 9., .05),
                  local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                  source_direction_C=-1, intended_final_direction_A_B=1,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True)
    return result
