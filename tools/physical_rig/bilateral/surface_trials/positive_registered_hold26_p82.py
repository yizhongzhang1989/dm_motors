"""Existing P82 held targets with the current, stricter .4 rad geometry.

No target law or source endpoint changes. Registered loaded-entry evidence and
the actual held/release observations remain separate admission requirements.
"""
from positive_k200_near_single_hold26_damped import (
    LOWER, UPPER, POSITION_BIN, finite, smooth, DURATION, ENTRY_MIN, ENTRY_MAX,
    P_CODE, D_CODE, PENETRATION_LIMIT, FACE, PROTOCOL, C_RELEASE_DIRECTION,
    NOMINAL_SPEED_MAX, displacement, target_at,
)
from positive_full_cycle35_p164 import (
    physical_bounds, physical_sample, physical_entry,
)

TRAVEL = LOCAL_TRAVEL = .4
PHASES = (0., 1., 9., 22.98, 25.98, 26.)
PLATEAU_WINDOWS = ((22.98, 25.98),)
MOTION_WINDOWS = ()
position_bounds = physical_bounds
check_sample = physical_sample


def entry(positions):
    result = physical_entry(positions)
    gap = UPPER - positions[2]
    end = displacement(DURATION, gap)
    if abs(end) + 2 * POSITION_BIN >= TRAVEL:
        raise ValueError('Held target lacks current travel headroom')
    result.update(
        clearance=gap, upper_clearance=gap, duration=DURATION,
        commanded_C_extrema=[end, 0.], first_plateau=end, second_plateau=None,
        nominal_command_speed_max=1.875 * (gap + .040) / 8.,
        local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
        terminal_hold=[22.98, 25.98], source_direction_C=-1,
        intended_loading_direction_A_B=1, contact_proven=False,
        registered_contact_start_required=True, free_proven=False,
        actual_motion_proven=False, target_excursion_is_not_actual_travel=True,
        original_target_law_unchanged=True, native_bridge_to_26_required=True,
        hardware_admission=False,
    )
    return result
