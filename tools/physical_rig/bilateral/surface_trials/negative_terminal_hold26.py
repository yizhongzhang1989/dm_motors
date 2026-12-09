"""Existing first lower-face loading segment followed by a fixed terminal hold.

No motor I/O or hardware admission. The first ten seconds and native gains
match negative_stepped_entry30_cycle26; its later step and departure are absent.
Actual sustained contact and input removal require independent measurement.
"""
import negative_stepped_entry30_cycle26 as prior

LOWER, UPPER, POSITION_BIN = prior.LOWER, prior.UPPER, prior.POSITION_BIN
finite = prior.finite
DURATION = 26.
ENTRY_MIN, ENTRY_MAX = prior.ENTRY_MIN, prior.ENTRY_MAX
LOCAL_TRAVEL = TRAVEL = prior.LOCAL_TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
P_CODE, D_CODE = prior.P_CODE, prior.D_CODE
FIRST_EXTRA = .050
HOLD_START = 10.
PHASES = (0., 1., 10., 22., 24., 26.)
PLATEAU_WINDOWS = ((10.5, 12.), (22., 26.))
HELD_WINDOW = (24., 26.)
MOTION_WINDOWS = ()
FACE = 'negative_terminal_hold26'
PROTOCOL = 'fixed_negative_terminal_hold26_v1'
C_LOADING_DIRECTION = 1
# The fixed-clock binding uses the input direction; this is not a motion claim.
C_RELEASE_DIRECTION = C_LOADING_DIRECTION
NOMINAL_SPEED_MAX = 1.875 * (ENTRY_MAX + FIRST_EXTRA) / 9.
physical_bounds = position_bounds = prior.physical_bounds
physical_sample = check_sample = prior.physical_sample
physical_entry = prior.physical_entry
valid_clearance = prior.valid_clearance


def displacement(t, clearance):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite terminal-hold input')
    return prior.displacement(min(t, HOLD_START), clearance)


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    return D_CODE


def target_at(index, anchor, clearance):
    damping_code(index)
    return prior.target_at(min(index, 5000), anchor, clearance)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2] - LOWER
    valid_clearance(clearance)
    end = displacement(DURATION, clearance)
    if end + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Terminal hold lacks local reference headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[0., end], first_plateau=end,
                  second_plateau=None, held_before_release_window=list(HELD_WINDOW),
                  hold_duration=16., source_direction_C=C_LOADING_DIRECTION,
                  intended_loading_direction_A_B=-1,
                  nominal_command_speed_max=1.875 * end / 9.,
                  source_damping_codes=[D_CODE],
                  local_penetration_limit=PENETRATION_LIMIT,
                  stiffness_slope_identifiable=False, contact_proven=False,
                  actual_stationary_contact_proven=False, free_proven=False,
                  actual_motion_proven=False, hardware_admission=False,
                  target_excursion_is_not_actual_travel=True)
    return result
