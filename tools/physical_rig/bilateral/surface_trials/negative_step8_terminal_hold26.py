"""AB619 loading prefix followed by a held-input release at26 seconds.

Keep the40mrad first extra,8mrad second step, gains and physical guards.
Holding the command does not prove stationary contact or successful release.
This module performs no motor I/O and grants no hardware admission.
"""
import negative_step8_entry30_cycle26 as prior

LOWER, UPPER, POSITION_BIN = prior.LOWER, prior.UPPER, prior.POSITION_BIN
finite = prior.finite
DURATION = prior.DURATION
ENTRY_MIN, ENTRY_MAX = prior.ENTRY_MIN, prior.ENTRY_MAX
LOCAL_TRAVEL = TRAVEL = prior.LOCAL_TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
P_CODE, D_CODE = prior.P_CODE, prior.D_CODE
FIRST_EXTRA, EXTRA = prior.FIRST_EXTRA, prior.EXTRA
FREEZE_PRIOR_AT = 18.
PHASES = (0., 1., 10., 12., 14., 18., 22., 24., 26.)
PLATEAU_WINDOWS = ((10.5, 12.), (14.5, 18.), (22., 26.))
HELD_WINDOW = (24., 26.)
MOTION_WINDOWS = ()
FACE = 'negative_step8_terminal_hold26'
PROTOCOL = 'fixed_negative_step8_terminal_hold26_v1'
# Direction of the loading input for fixed-clock endpoint binding; no motion claim.
C_LOADING_DIRECTION = C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = prior.NOMINAL_SPEED_MAX
physical_bounds = position_bounds = prior.physical_bounds
physical_sample = check_sample = prior.physical_sample
physical_entry = prior.physical_entry
valid_clearance = prior.valid_clearance
damping_code = prior.damping_code


def displacement(t, clearance):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite terminal hold input')
    return prior.displacement(min(t, FREEZE_PRIOR_AT), clearance)


def target_at(index, anchor, clearance):
    damping_code(index)
    return prior.target_at(min(index, 9000), anchor, clearance)


def entry(positions):
    result = prior.entry(positions)
    end = displacement(DURATION, result['clearance'])
    result.update(duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[0., end], second_plateau=end,
                  plateau_windows=[list(v) for v in PLATEAU_WINDOWS],
                  held_before_release_window=list(HELD_WINDOW),
                  stationary_command_segments=[[10., 12.], [14., 26.]],
                  second_hold_duration=12., source_direction_C=1,
                  intended_loading_direction_A_B=-1,
                  actual_stationary_contact_proven=False,
                  contact_proven=False, free_proven=False,
                  actual_motion_proven=False, hardware_admission=False)
    result.pop('intended_final_direction_A_B', None)
    return result
