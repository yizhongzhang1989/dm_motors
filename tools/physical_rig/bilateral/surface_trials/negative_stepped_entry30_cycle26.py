"""Same finite stepped contact input, admitting entry clearances up to .30 rad.

The physical .4 rad travel, .05 rad penetration, speed and effort guards stay
unchanged. At .30 rad entry the largest C target excursion is .358 rad and the
nominal approach peak is .072917 rad/s. This avoids an extra positioning trial
after a completed contact departure. Command geometry is not actual motion.
"""
import negative_stepped_hold26 as prior
from positive_two_plateau_cycle26 import smooth
from free_speed_sweep import integrated_edge, finite, POSITION_BIN

DURATION = prior.DURATION
P_CODE, D_CODE = prior.P_CODE, prior.D_CODE
LOWER, UPPER = prior.LOWER, prior.UPPER
LOCAL_TRAVEL, TRAVEL = prior.LOCAL_TRAVEL, prior.TRAVEL
PENETRATION_LIMIT = prior.PENETRATION_LIMIT
ENTRY_MIN, ENTRY_MAX = .15, .30
FIRST_EXTRA = .050
STEP_START, STEP_END, EXTRA = prior.STEP_START, prior.STEP_END, prior.EXTRA
PROTOCOL = 'fixed_negative_stepped_entry30_cycle26_v1'
FACE = 'negative_stepped_entry30_cycle26'
C_RELEASE_DIRECTION = prior.C_RELEASE_DIRECTION
PHASES, PLATEAU_WINDOWS, MOTION_WINDOWS = prior.PHASES, prior.PLATEAU_WINDOWS, prior.MOTION_WINDOWS
NOMINAL_SPEED_MAX = max(1.875 * (ENTRY_MAX + FIRST_EXTRA) / 9., .05)
physical_bounds = prior.physical_bounds
position_bounds = physical_bounds
physical_sample = prior.physical_sample
check_sample = physical_sample
physical_entry = prior.physical_entry
damping_code = prior.damping_code


def valid_clearance(clearance):
    if not finite(clearance) or not ENTRY_MIN - 1e-12 <= clearance <= ENTRY_MAX + 1e-12:
        raise ValueError('Measured lower-face entry clearance must be .15 to .30 rad')


def displacement(t, clearance):
    valid_clearance(clearance)
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite stepped contact input')
    first = clearance + FIRST_EXTRA
    if t <= 10.:
        base = first * smooth((t - 1.) / 9.)
    elif t <= 18.:
        base = first
    else:
        elapsed = t - 18.
        travel = .5 * integrated_edge(elapsed / .5) if elapsed < .5 else elapsed - .25
        base = first - .05 * travel
    return base + EXTRA * smooth((t - STEP_START) / (STEP_END - STEP_START))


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
    end = displacement(DURATION, clearance)
    if max(abs(high), abs(end)) + POSITION_BIN >= LOCAL_TRAVEL:
        raise ValueError('Stepped input lacks original local headroom')
    result.update(clearance=clearance, lower_clearance=clearance,
                  duration=DURATION, release_face=FACE,
                  commanded_C_extrema=[min(0., end), high],
                  first_plateau=clearance + FIRST_EXTRA, second_plateau=high,
                  plateau_windows=[list(v) for v in PLATEAU_WINDOWS],
                  hold_duration=6., loaded_interval_duration=8.,
                  stationary_command_segments=[[10., 12.], [14., 18.]],
                  extra_step_rad=EXTRA, extra_step_window_s=[STEP_START, STEP_END],
                  nominal_command_speed_max=max(1.875 * (clearance + FIRST_EXTRA) / 9., .05),
                  source_direction_C=-1, intended_final_direction_A_B=1,
                  local_penetration_limit=PENETRATION_LIMIT,
                  source_damping_codes=[D_CODE], damping_transition_s=None,
                  stiffness_slope_identifiable=False, actual_load_contrast_proven=False,
                  contact_proven=False, free_proven=False, actual_motion_proven=False,
                  target_excursion_is_not_actual_travel=True, hardware_admission=False)
    return result
