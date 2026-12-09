"""Finite repeated loading within the executed lower-face target envelope.

The first ten seconds equal the existing stepped approach. Two seven-second
load/unload cycles use exactly its .008 rad excursion, followed by a two-second
hold at the lower load. This is a prospective response probe, not static-slope
identification, calibrated force measurement, or hardware admission.
"""
import math
import negative_stepped_entry30_cycle26 as prior

LOWER, UPPER, POSITION_BIN = prior.LOWER, prior.UPPER, prior.POSITION_BIN
DURATION = 26.
ENTRY_MIN, ENTRY_MAX = prior.ENTRY_MIN, prior.ENTRY_MAX
LOCAL_TRAVEL = TRAVEL = prior.LOCAL_TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
P_CODE, D_CODE = prior.P_CODE, prior.D_CODE
FIRST_EXTRA, EXTRA = prior.FIRST_EXTRA, prior.EXTRA
CYCLE_START, CYCLE_END, CYCLE_PERIOD = 10., 24., 7.
CYCLE_WINDOWS = ((10., 17.), (17., 24.))
BRANCH_WINDOWS = ((10., 13.5), (13.5, 17.), (17., 20.5), (20.5, 24.))
HELD_WINDOW = (24., 26.)
PLATEAU_WINDOWS = (HELD_WINDOW,)
MOTION_WINDOWS = ()
PHASES = (0., 1., 10., 13.5, 17., 20.5, 24., 26.)
FACE = 'negative_cyclic_load26'
PROTOCOL = 'fixed_negative_cyclic_load26_v1'
C_LOADING_DIRECTION = C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = prior.NOMINAL_SPEED_MAX
finite = prior.finite
physical_bounds = position_bounds = prior.physical_bounds
physical_sample = check_sample = prior.physical_sample
physical_entry = prior.physical_entry
valid_clearance = prior.valid_clearance
damping_code = prior.damping_code


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite cyclic loading input')
    if t <= CYCLE_START:
        return prior.displacement(t, clearance)
    first = clearance + FIRST_EXTRA
    if t >= CYCLE_END:
        return first
    phase = 2. * math.pi * (t - CYCLE_START) / CYCLE_PERIOD
    return first + .5 * EXTRA * (1. - math.cos(phase))


def target_at(index, anchor, clearance):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500., clearance) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = physical_entry(positions)
    clearance = positions[2] - LOWER
    valid_clearance(clearance)
    high = clearance + FIRST_EXTRA + EXTRA
    if high + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Cyclic input lacks original local headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[0., high],
                  first_plateau=clearance + FIRST_EXTRA,
                  extra_excursion_rad=EXTRA,
                  cycle_windows=[list(v) for v in CYCLE_WINDOWS],
                  loading_unloading_windows=[list(v) for v in BRANCH_WINDOWS],
                  cycle_period_s=CYCLE_PERIOD,
                  held_before_release_window=list(HELD_WINDOW),
                  stationary_command_segments=[list(HELD_WINDOW)],
                  source_direction_C=C_LOADING_DIRECTION,
                  loading_direction_A_B=-1,
                  unloading_direction_A_B=1,
                  nominal_command_speed_max=NOMINAL_SPEED_MAX,
                  cycle_command_speed_max=math.pi * EXTRA / CYCLE_PERIOD,
                  source_damping_codes=[D_CODE],
                  local_penetration_limit=PENETRATION_LIMIT,
                  contact_proven=False, actual_stationary_contact_proven=False,
                  stiffness_slope_identifiable=False, free_proven=False,
                  actual_motion_proven=False, hardware_admission=False,
                  target_excursion_is_not_actual_travel=True)
    return result
