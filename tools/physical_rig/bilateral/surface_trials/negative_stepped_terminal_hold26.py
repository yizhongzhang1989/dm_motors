"""Existing lower-face two-level loading followed by direct fixed-time release.

The first eighteen seconds match negative_stepped_entry30_cycle26, including
its existing .008 rad second step. The second target stays constant14..26.
No I/O or admission; actual terminal contact and recovery need measurement.
"""
import negative_stepped_entry30_cycle26 as prior

LOWER, UPPER, POSITION_BIN = prior.LOWER, prior.UPPER, prior.POSITION_BIN
finite = prior.finite
DURATION = 26.
ENTRY_MIN, ENTRY_MAX = prior.ENTRY_MIN, prior.ENTRY_MAX
LOCAL_TRAVEL = TRAVEL = prior.LOCAL_TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
P_CODE, D_CODE = prior.P_CODE, prior.D_CODE
SECOND_HOLD_START = 14.
FREEZE_PRIOR_AT = 18.
PHASES = (0., 1., 10., 12., 14., 18., 22., 24., 26.)
PLATEAU_WINDOWS = ((10.5, 12.), (14.5, 18.), (22., 26.))
HELD_WINDOW = (24., 26.)
MOTION_WINDOWS = ()
FACE = 'negative_stepped_terminal_hold26'
PROTOCOL = 'fixed_negative_stepped_terminal_hold26_v1'
C_LOADING_DIRECTION = 1
C_RELEASE_DIRECTION = C_LOADING_DIRECTION
NOMINAL_SPEED_MAX = prior.NOMINAL_SPEED_MAX
physical_bounds = position_bounds = prior.physical_bounds
physical_sample = check_sample = prior.physical_sample
physical_entry = prior.physical_entry
valid_clearance = prior.valid_clearance
damping_code = prior.damping_code


def displacement(t, clearance):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite stepped terminal input')
    return prior.displacement(min(t, FREEZE_PRIOR_AT), clearance)


def target_at(index, anchor, clearance):
    damping_code(index)
    return prior.target_at(min(index, 9000), anchor, clearance)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2] - LOWER
    valid_clearance(clearance)
    end = displacement(DURATION, clearance)
    if end + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Stepped terminal input lacks local reference headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[0., end], first_plateau=clearance+.050,
                  second_plateau=end, extra_step_rad=.008,
                  extra_step_window_s=[12., 14.],
                  held_before_release_window=list(HELD_WINDOW),
                  stationary_command_segments=[[10., 12.], [14., 26.]],
                  second_hold_duration=12., source_direction_C=C_LOADING_DIRECTION,
                  intended_loading_direction_A_B=-1,
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  source_damping_codes=[D_CODE],
                  local_penetration_limit=PENETRATION_LIMIT,
                  stiffness_slope_identifiable=False, contact_proven=False,
                  actual_stationary_contact_proven=False, free_proven=False,
                  actual_motion_proven=False, hardware_admission=False,
                  target_excursion_is_not_actual_travel=True)
    return result
